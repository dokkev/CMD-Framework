"""Compiled kernels of the packaging's planar geometry (numba).

Each one is the loop form of an array expression in ``packaging``, with the
same arithmetic in the same order, so that the results match the array form.
The array form called numpy dozens of times per small polygon pair; here a
whole batch of samples runs in one compiled call.
"""

from __future__ import annotations

import math

import numpy as np
from numba import njit



@njit(cache=True, inline="always")
def _point_segment(px, py, sx, sy, ex, ey):
    dx, dy = ex - sx, ey - sy
    length_squared = dx * dx + dy * dy
    t = ((px - sx) * dx + (py - sy) * dy) / length_squared if length_squared > 0.0 else 0.0
    t = min(max(t, 0.0), 1.0)
    nx, ny = px - (sx + t * dx), py - (sy + t * dy)
    return math.sqrt(nx * nx + ny * ny)


@njit(cache=True, inline="always")
def _point_segment_squared(px, py, sx, sy, ex, ey):
    """The square under :func:`_point_segment`'s root (the root of the least of
    several is the least of their roots, as the root is monotone and rounded)."""

    dx, dy = ex - sx, ey - sy
    length_squared = dx * dx + dy * dy
    t = ((px - sx) * dx + (py - sy) * dy) / length_squared if length_squared > 0.0 else 0.0
    t = min(max(t, 0.0), 1.0)
    nx, ny = px - (sx + t * dx), py - (sy + t * dy)
    return nx * nx + ny * ny


@njit(cache=True, inline="always")
def _cross(ox, oy, px, py, qx, qy):
    return (px - ox) * (qy - oy) - (py - oy) * (qx - ox)


@njit(cache=True, inline="always")
def _segments_cross(ax, ay, bx, by, cx, cy, dx, dy):
    d1, d2 = _cross(ax, ay, bx, by, cx, cy), _cross(ax, ay, bx, by, dx, dy)
    d3, d4 = _cross(cx, cy, dx, dy, ax, ay), _cross(cx, cy, dx, dy, bx, by)
    collinear = d1 == 0.0 and d2 == 0.0
    return d1 * d2 <= 0.0 and d3 * d4 <= 0.0 and not collinear


@njit(cache=True)
def pose_polygon(local, origin, axis):
    """``assembly.Poses.polygon`` for a moving body: ``(m, 2)`` points in the
    body's frame placed at each ``origin`` along each unit ``axis``
    (``(n, 2)``), ``origin + x e + z n`` with ``n = (-e_z, e_x)``, in its order."""

    n, m = origin.shape[0], local.shape[0]
    out = np.empty((n, m, 2))
    for i in range(n):
        ox, oz, ex, ez = origin[i, 0], origin[i, 1], axis[i, 0], axis[i, 1]
        for p in range(m):
            lx, lz = local[p, 0], local[p, 1]
            out[i, p, 0] = ox + lx * ex + lz * -ez
            out[i, p, 1] = oz + lx * ez + lz * ex
    return out


@njit(cache=True)
def point_segment_distance(point, start, end):
    """Distance from ``point[i]`` to segment ``start[i]-end[i]`` (``(n, 2)`` each)."""

    out = np.empty(len(start))
    for i in range(len(start)):
        out[i] = _point_segment(point[i, 0], point[i, 1], start[i, 0], start[i, 1], end[i, 0], end[i, 1])
    return out


@njit(cache=True)
def segments_cross(start, end, q0, q1):
    out = np.empty(len(start), dtype=np.bool_)
    for i in range(len(start)):
        out[i] = _segments_cross(start[i, 0], start[i, 1], end[i, 0], end[i, 1],
                                 q0[i, 0], q0[i, 1], q1[i, 0], q1[i, 1])
    return out


@njit(cache=True, inline="always")
def _inside(px, py, polygon):
    """Whether the point lies inside (or on) the convex polygon ``(m, 2)``."""

    m = len(polygon)
    all_positive, all_negative = True, True
    for a in range(m):
        b = (a + 1) % m
        ex, ey = polygon[b, 0] - polygon[a, 0], polygon[b, 1] - polygon[a, 1]
        ox, oy = px - polygon[a, 0], py - polygon[a, 1]
        value = ex * oy - ey * ox
        if value < 0.0:
            all_positive = False
        if value > 0.0:
            all_negative = False
    return all_positive or all_negative


@njit(cache=True)
def inside(points, polygons):
    """``(n, p)``: whether ``points[i, j]`` lies inside the convex ``polygons[i]``."""

    out = np.empty((points.shape[0], points.shape[1]), dtype=np.bool_)
    for i in range(points.shape[0]):
        for j in range(points.shape[1]):
            out[i, j] = _inside(points[i, j, 0], points[i, j, 1], polygons[i])
    return out


@njit(cache=True)
def probe_polygon(start, end, polygons):
    """``(n, k)``: whether the probe ``start[i, j] -> end[i, j]`` starts inside
    the convex ``polygons[i]`` or crosses one of its edges (see ``packaging.probe_blocked``)."""

    out = np.empty((start.shape[0], start.shape[1]), dtype=np.bool_)
    m = polygons.shape[1]
    for i in range(start.shape[0]):
        polygon = polygons[i]
        low_x, high_x = polygon[:, 0].min(), polygon[:, 0].max()
        low_y, high_y = polygon[:, 1].min(), polygon[:, 1].max()
        for j in range(start.shape[1]):
            sx, sy, ex, ey = start[i, j, 0], start[i, j, 1], end[i, j, 0], end[i, j, 1]
            if (max(sx, ex) < low_x or min(sx, ex) > high_x or max(sy, ey) < low_y
                    or min(sy, ey) > high_y):  # the boxes apart: no hit
                out[i, j] = False
                continue
            hit = _inside(sx, sy, polygon)
            a = 0
            while not hit and a < m:
                b = (a + 1) % m
                hit = _segments_cross(sx, sy, ex, ey, polygon[a, 0], polygon[a, 1], polygon[b, 0], polygon[b, 1])
                a += 1
            out[i, j] = hit
    return out


@njit(cache=True, inline="always")
def _separation_one(first, second):
    """Signed separation of two convex polygons ``(m, 2)``, ``(k, 2)`` (see :func:`separation`)."""

    best = -np.inf
    for which in range(2):
        polygon = first if which == 0 else second
        m = len(polygon)
        for a in range(m):
            b = (a + 1) % m
            ex, ey = polygon[b, 0] - polygon[a, 0], polygon[b, 1] - polygon[a, 1]
            nx, ny = ey, -ex
            length = math.sqrt(nx * nx + ny * ny)
            if not length > 0.0:  # a repeated vertex is no axis
                continue
            nx, ny = nx / length, ny / length
            low1, high1 = np.inf, -np.inf
            for p in range(first.shape[0]):
                value = nx * first[p, 0] + ny * first[p, 1]
                low1, high1 = min(low1, value), max(high1, value)
            low2, high2 = np.inf, -np.inf
            for p in range(second.shape[0]):
                value = nx * second[p, 0] + ny * second[p, 1]
                low2, high2 = min(low2, value), max(high2, value)
            best = max(best, max(low2 - high1, low1 - high2))
    return best


@njit(cache=True)
def separation(first, second):
    """Signed separation of convex polygons per sample (see ``packaging._separation``)."""

    count = first.shape[0]
    out = np.empty(count)
    for i in range(count):
        out[i] = _separation_one(first[i], second[i])
    return out


@njit(cache=True, inline="always")
def _polygons_gap_one(first, second):
    """Gap between two convex polygons ``(m, 2)``, ``(k, 2)``, 0 when they touch or overlap."""

    m, k = first.shape[0], second.shape[0]
    for p in range(m):
        if _inside(first[p, 0], first[p, 1], second):
            return 0.0
    for q in range(k):
        if _inside(second[q, 0], second[q, 1], first):
            return 0.0
    # The least of the edges' distances, as before, in less work (2026-12-07):
    # a crossing is 0 at once (no distance is below it), and the squares'
    # least takes the one root (the root is monotone and correctly rounded).
    least = np.inf
    for a in range(m):
        b = (a + 1) % m
        p0x, p0y, p1x, p1y = first[a, 0], first[a, 1], first[b, 0], first[b, 1]
        for c in range(k):
            d = (c + 1) % k
            q0x, q0y, q1x, q1y = second[c, 0], second[c, 1], second[d, 0], second[d, 1]
            if _segments_cross(p0x, p0y, p1x, p1y, q0x, q0y, q1x, q1y):
                return 0.0
            least = min(least,
                        _point_segment_squared(p0x, p0y, q0x, q0y, q1x, q1y),
                        _point_segment_squared(p1x, p1y, q0x, q0y, q1x, q1y),
                        _point_segment_squared(q0x, q0y, p0x, p0y, p1x, p1y),
                        _point_segment_squared(q1x, q1y, p0x, p0y, p1x, p1y))
    return math.sqrt(least)


@njit(cache=True)
def polygons_gap(first, second):
    """Gap between convex polygons per sample, 0 when they touch or overlap."""

    count = first.shape[0]
    out = np.empty(count)
    for i in range(count):
        out[i] = _polygons_gap_one(first[i], second[i])
    return out


@njit(cache=True)
def polygon_pair_gaps(first, second, broad, band, signed, apart):
    """``assembly._gap`` for two posed convex polygons ``(n, m, 2)``, ``(n, k, 2)``
    in one pass (2026-12-06): with ``broad`` (parts of different bodies) a
    sample whose bounding boxes are more than ``band`` apart reports that box
    gap; the rest their exact gap, made negative by the overlap's depth
    (``signed``) where it is at most ``apart``."""

    count = first.shape[0]
    out = np.empty(count)
    for i in range(count):
        if broad:
            lx, lz, hx, hz = np.inf, np.inf, -np.inf, -np.inf
            for p in range(first.shape[1]):
                lx, lz = min(lx, first[i, p, 0]), min(lz, first[i, p, 1])
                hx, hz = max(hx, first[i, p, 0]), max(hz, first[i, p, 1])
            olx, olz, ohx, ohz = np.inf, np.inf, -np.inf, -np.inf
            for p in range(second.shape[1]):
                olx, olz = min(olx, second[i, p, 0]), min(olz, second[i, p, 1])
                ohx, ohz = max(ohx, second[i, p, 0]), max(ohz, second[i, p, 1])
            box = math.hypot(max(max(olx - hx, lx - ohx), 0.0), max(max(olz - hz, lz - ohz), 0.0))
            if box > band:
                out[i] = box
                continue
        gap = _polygons_gap_one(first[i], second[i])
        if signed and gap <= apart:
            depth = _separation_one(first[i], second[i])
            if depth < 0.0:
                gap = depth
        out[i] = gap
    return out


@njit(cache=True)
def polygon_to_disk(polygons, centers, radius):
    """Gap from polygons to disks at ``centers`` per sample (negative: overlap)."""

    count, m = polygons.shape[0], polygons.shape[1]
    out = np.empty(count)
    for i in range(count):
        cx, cy = centers[i, 0], centers[i, 1]
        if _inside(cx, cy, polygons[i]):
            out[i] = 0.0 - radius
            continue
        least = np.inf
        for a in range(m):
            b = (a + 1) % m
            least = min(least, _point_segment(cx, cy, polygons[i, a, 0], polygons[i, a, 1],
                                              polygons[i, b, 0], polygons[i, b, 1]))
        out[i] = least - radius
    return out


@njit(cache=True, inline="always")
def _box_distance(x, z, radius, rear, front):
    dx = max(max(-rear - x, 0.0), x - front)
    dz = max(abs(z) - radius, 0.0)
    if dx == 0.0:  # hypot(0, d) is |d| exactly (C99 F.9.4.3): the call only when both are off
        return dz
    if dz == 0.0:
        return dx
    return math.hypot(dx, dz)


@njit(cache=True, inline="always")
def _footprint_segment(sx, sy, ex, ey, radius, rear, front, cap):
    """Distance from one segment (servo frame) to the footprint: the box
    ``[-rear, front] x [-radius, radius]`` and, if ``cap`` > 0, a disk of
    ``cap`` about the shaft (a D-shaped body: ``front`` 0, ``cap`` the radius)."""

    # The same value as the min of the disk's and the box's distances, each
    # piece as before, in less work (2026-12-07): a crossing or an end inside
    # the box is 0 at once (the disk's is never below), and the box's corners
    # take one root.
    cx = (-rear, front, front, -rear)
    cz = (-radius, -radius, radius, radius)
    for k in range(4):
        n = (k + 1) % 4
        if _segments_cross(sx, sy, ex, ey, cx[k], cz[k], cx[n], cz[n]):
            return 0.0
    to_box = min(_box_distance(sx, sy, radius, rear, front), _box_distance(ex, ey, radius, rear, front))
    if to_box == 0.0:
        return 0.0
    corner = np.inf
    for k in range(4):
        corner = min(corner, _point_segment_squared(cx[k], cz[k], sx, sy, ex, ey))
    to_box = min(to_box, math.sqrt(corner))
    disk = max(_point_segment(0.0, 0.0, sx, sy, ex, ey) - cap, 0.0) if cap > 0.0 else np.inf
    return min(disk, to_box)


@njit(cache=True)
def footprint_distance(start, end, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """Distance from each segment (linkage plane) to a servo footprint: pivot,
    the unit ``forward`` and ``side`` axes, radius and rear extent."""

    out = np.empty(len(start))
    for i in range(len(start)):
        ax, az = start[i, 0] - pivot_x, start[i, 1] - pivot_z
        bx, bz = end[i, 0] - pivot_x, end[i, 1] - pivot_z
        out[i] = _footprint_segment(ax * fx + az * fz, ax * sx + az * sz,
                                    bx * fx + bz * fz, bx * sx + bz * sz, radius, rear, front, cap)
    return out


@njit(cache=True)
def polygon_to_footprint(polygons, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """Gap from polygons to a servo footprint per sample (0 when they touch or overlap)."""

    count, m = polygons.shape[0], polygons.shape[1]
    out = np.empty(count)
    for i in range(count):
        if _inside(pivot_x, pivot_z, polygons[i]):
            out[i] = 0.0
            continue
        least = np.inf
        for a in range(m):
            b = (a + 1) % m
            ax, az = polygons[i, a, 0] - pivot_x, polygons[i, a, 1] - pivot_z
            bx, bz = polygons[i, b, 0] - pivot_x, polygons[i, b, 1] - pivot_z
            least = min(least, _footprint_segment(ax * fx + az * fz, ax * sx + az * sz,
                                                  bx * fx + bz * fz, bx * sx + bz * sz, radius, rear, front, cap))
        out[i] = least
    return out


@njit(cache=True, inline="always")
def _box_gap(polygon, olx, olz, ohx, ohz):
    """The gap of a polygon's bounding box to the box ``[olx, ohx] x [olz, ohz]``
    (``assembly._gap``'s broad phase)."""

    lx, lz, hx, hz = np.inf, np.inf, -np.inf, -np.inf
    for p in range(polygon.shape[0]):
        lx, lz = min(lx, polygon[p, 0]), min(lz, polygon[p, 1])
        hx, hz = max(hx, polygon[p, 0]), max(hz, polygon[p, 1])
    return math.hypot(max(max(olx - hx, lx - ohx), 0.0), max(max(olz - hz, lz - ohz), 0.0))


@njit(cache=True)
def polygon_disk_gaps(count, polygons, centers, radius, broad, band):
    """``assembly._gap`` of a polygon and a disk at ``count`` samples in one
    pass (2026-12-07): ``polygons`` ``(n, m, 2)`` and ``centers`` ``(n, 2)``,
    or one row of either for a part that does not move. With ``broad`` a
    sample whose bounding boxes are more than ``band`` apart reports that box
    gap; the rest :func:`polygon_to_disk`'s (negative: overlap)."""

    out = np.empty(count)
    for i in range(count):
        polygon = polygons[0 if polygons.shape[0] == 1 else i]
        j = 0 if centers.shape[0] == 1 else i
        cx, cy = centers[j, 0], centers[j, 1]
        if broad:
            box = _box_gap(polygon, cx - radius, cy - radius, cx + radius, cy + radius)
            if box > band:
                out[i] = box
                continue
        if _inside(cx, cy, polygon):
            out[i] = 0.0 - radius
            continue
        least = np.inf
        m = polygon.shape[0]
        for a in range(m):
            b = (a + 1) % m
            least = min(least, _point_segment_squared(cx, cy, polygon[a, 0], polygon[a, 1],
                                                      polygon[b, 0], polygon[b, 1]))
        out[i] = math.sqrt(least) - radius
    return out


@njit(cache=True)
def polygon_footprint_gaps(count, polygons, outline, broad, band, signed, apart,
                           pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """``assembly._gap`` of a polygon and a servo footprint (its ``outline``)
    at ``count`` samples in one pass (2026-12-07): ``polygons`` ``(n, m, 2)``,
    or one row for a part that does not move. The broad phase as
    :func:`polygon_disk_gaps`; the rest :func:`polygon_to_footprint`'s gap,
    made negative by the overlap's depth (``signed``) where it is at most
    ``apart`` (``shapes.signed_gaps``)."""

    olx, olz, ohx, ohz = np.inf, np.inf, -np.inf, -np.inf
    for p in range(outline.shape[0]):
        olx, olz = min(olx, outline[p, 0]), min(olz, outline[p, 1])
        ohx, ohz = max(ohx, outline[p, 0]), max(ohz, outline[p, 1])
    out = np.empty(count)
    for i in range(count):
        polygon = polygons[0 if polygons.shape[0] == 1 else i]
        if broad:
            box = _box_gap(polygon, olx, olz, ohx, ohz)
            if box > band:
                out[i] = box
                continue
        if _inside(pivot_x, pivot_z, polygon):
            gap = 0.0
        else:
            gap = np.inf
            m = polygon.shape[0]
            for a in range(m):
                b = (a + 1) % m
                gap = min(gap, _segment_to_footprint(polygon[a, 0], polygon[a, 1], polygon[b, 0], polygon[b, 1],
                                                     pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap))
        if signed and gap <= apart:
            depth = _separation_one(polygon, outline)
            if depth < 0.0:
                gap = depth
        out[i] = gap
    return out


@njit(cache=True, inline="always")
def _segment_to_footprint(x0, z0, x1, z1, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """:func:`_footprint_segment` of a linkage-plane segment."""

    ax, az = x0 - pivot_x, z0 - pivot_z
    bx, bz = x1 - pivot_x, z1 - pivot_z
    return _footprint_segment(ax * fx + az * fz, ax * sx + az * sz, bx * fx + bz * fz, bx * sx + bz * sz,
                              radius, rear, front, cap)


@njit(cache=True)
def _arc_to_footprint(x0, z0, x1, z1, sagitta, segments, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front,
                      cap):
    """The least distance to the footprint of the arc ``(x0, z0) -> (x1, z1)``
    in ``segments`` pieces (``core.geometry._occlusion_kernels.arc_points``'
    points; here each turned from the last by the step, 3 trig calls an arc,
    not 2 per point, equal to ~1e-13 mm), 0 once a piece touches."""

    cx, cz = x1 - x0, z1 - z0
    length = math.sqrt(cx * cx + cz * cz)
    if sagitta == 0.0 or length == 0.0:
        return _segment_to_footprint(x0, z0, x1, z1, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap)
    bow = abs(sagitta)
    r = (length * length / 4.0 + bow * bow) / (2.0 * bow)
    shift = sagitta - math.copysign(r, sagitta)
    ox, oz = (x0 + x1) / 2.0 - cz / length * shift, (z0 + z1) / 2.0 + cx / length * shift
    # The arc turns about its centre by twice the half angle the chord subtends,
    # clockwise for a bow to the chord's left (past a semicircle, the long way).
    step = -math.copysign(2.0 * math.atan2(length / 2.0, r - bow), sagitta) / segments
    c, s = math.cos(step), math.sin(step)
    vx, vz = x0 - ox, z0 - oz
    least, lx, lz = np.inf, x0, z0
    for j in range(1, segments + 1):
        vx, vz = c * vx - s * vz, s * vx + c * vz
        qx, qz = (ox + vx, oz + vz) if j < segments else (x1, z1)
        least = min(least, _segment_to_footprint(lx, lz, qx, qz, pivot_x, pivot_z, fx, fz, sx, sz,
                                                 radius, rear, front, cap))
        if least <= 0.0:
            return least
        lx, lz = qx, qz
    return least


@njit(cache=True)
def _turned_edges_gap(outline, c, s, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """The least distance to a footprint of ``outline``'s edges turned by each
    ``(c, s)`` about ``O`` (``shapes.turn_points``)."""

    m = outline.shape[0]
    least = np.inf
    for t in range(len(c)):
        for a in range(m):
            b = (a + 1) % m
            least = min(least, _segment_to_footprint(
                c[t] * outline[a, 0] - s[t] * outline[a, 1], s[t] * outline[a, 0] + c[t] * outline[a, 1],
                c[t] * outline[b, 0] - s[t] * outline[b, 1], s[t] * outline[b, 0] + c[t] * outline[b, 1],
                pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap))
    return least


@njit(cache=True)
def servo_pair_gap(pip_outline, pip_c, pip_s, mcp_outline, mcp_c, mcp_s, pip, mcp, signed, touching):
    """``Packaging.mcp_servo_gap_mm`` in one pass (2026-12-07): the PIP
    servo's edges turned by ``(pip_c, pip_s)`` against the MCP servo's
    footprint and the MCP servo's turned by ``(mcp_c, mcp_s)`` against the
    PIP servo's (``pip``, ``mcp``: each footprint's pivot, axes and sizes),
    the least; with ``signed``, a gap at most ``touching`` made negative by
    the least separation of the turned PIP servo and the MCP servo's outline."""

    gap = min(_turned_edges_gap(pip_outline, pip_c, pip_s, mcp[0], mcp[1], mcp[2], mcp[3], mcp[4], mcp[5],
                                mcp[6], mcp[7], mcp[8], mcp[9]),
              _turned_edges_gap(mcp_outline, mcp_c, mcp_s, pip[0], pip[1], pip[2], pip[3], pip[4], pip[5],
                                pip[6], pip[7], pip[8], pip[9]))
    if signed and gap <= touching:
        m = pip_outline.shape[0]
        turned = np.empty((m, 2))
        depth = np.inf
        for t in range(len(pip_c)):
            for p in range(m):
                turned[p, 0] = pip_c[t] * pip_outline[p, 0] - pip_s[t] * pip_outline[p, 1]
                turned[p, 1] = pip_s[t] * pip_outline[p, 0] + pip_c[t] * pip_outline[p, 1]
            depth = min(depth, _separation_one(turned, mcp_outline))
        if depth < 0.0:
            gap = min(gap, depth)
    return gap


@njit(cache=True)
def arcs_footprint_distance(a, ends, sagittas, segments, pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap):
    """Per sagitta, the least distance to a servo footprint of the arcs from
    ``a`` to each of ``ends`` (``core.geometry._occlusion_kernels.arc_points``,
    ``segments`` pieces), 0 once one touches or overlaps it (2026-12-06).

    An arc of sagitta ``s`` no longer than half its chord lies within ``|s|``
    of the chord, so it is no nearer than the chord's distance less ``|s|``
    (the distance moves by at most what the point does): the ends are taken
    nearest chord first, and once that bound passes the least so far, no
    later arc can lower it (2026-12-07)."""

    n = ends.shape[0]
    chord = np.empty(n)
    shortest = np.inf
    for i in range(n):
        chord[i] = _segment_to_footprint(a[0], a[1], ends[i, 0], ends[i, 1], pivot_x, pivot_z, fx, fz, sx, sz,
                                         radius, rear, front, cap)
        shortest = min(shortest, 0.5 * math.hypot(ends[i, 0] - a[0], ends[i, 1] - a[1]))
    order = np.argsort(chord)
    out = np.empty(len(sagittas))
    for k in range(len(sagittas)):
        bow = abs(sagittas[k])
        bounded = bow <= shortest
        least = np.inf
        for r in range(n):
            i = order[r]
            if bounded and chord[i] - bow - 1e-9 > least:
                break
            least = min(least, _arc_to_footprint(a[0], a[1], ends[i, 0], ends[i, 1], sagittas[k], segments,
                                                 pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap))
            if least <= 0.0:
                break
        out[k] = least
    return out


@njit(cache=True)
def mcp_polygon_gaps(polygons, reach, exact, coarse_c, coarse_s, slack, fine_c, fine_s,
                     pivot_x, pivot_z, fx, fz, sx, sz, radius, rear, front, cap,
                     signed, touching, depth_c, depth_s, outline):
    """``gaps.mcp_servo_gaps`` in one pass (2026-12-06): each polygon's least
    edge gap to the MCP servo over the MCP angles (the edges turned by
    ``(c, s)``: ``x' = c x - s z``, ``z' = s x + c z``), an edge farther than
    ``exact`` by the ``|p| - reach`` bound reporting it, else the coarse
    angles less ``slack``, else every angle; with ``signed``, a polygon at most
    ``touching`` away made negative by its least separation over the
    ``depth`` turns."""

    n, m = polygons.shape[0], polygons.shape[1]
    out = np.empty(n)
    turned = np.empty((m, 2))
    for i in range(n):
        least = np.inf
        for a in range(m):
            b = (a + 1) % m
            x0, z0, x1, z1 = polygons[i, a, 0], polygons[i, a, 1], polygons[i, b, 0], polygons[i, b, 1]
            gap = _point_segment(0.0, 0.0, x0, z0, x1, z1) - reach
            if gap <= exact:
                for stage in range(2):
                    cs, ss = (coarse_c, coarse_s) if stage == 0 else (fine_c, fine_s)
                    nearest = np.inf
                    for t in range(len(cs)):
                        c, s = cs[t], ss[t]
                        ax, az = c * x0 - s * z0 - pivot_x, s * x0 + c * z0 - pivot_z
                        bx, bz = c * x1 - s * z1 - pivot_x, s * x1 + c * z1 - pivot_z
                        nearest = min(nearest, _footprint_segment(ax * fx + az * fz, ax * sx + az * sz,
                                                                  bx * fx + bz * fz, bx * sx + bz * sz,
                                                                  radius, rear, front, cap))
                    gap = nearest - slack if stage == 0 else nearest
                    if gap > exact:
                        break
            least = min(least, gap)
        if signed and least <= touching:
            depth = np.inf
            for t in range(len(depth_c)):
                c, s = depth_c[t], depth_s[t]
                for p in range(m):
                    turned[p, 0] = c * polygons[i, p, 0] - s * polygons[i, p, 1]
                    turned[p, 1] = s * polygons[i, p, 0] + c * polygons[i, p, 1]
                depth = min(depth, _separation_one(turned, outline))
            if depth < 0.0:
                least = depth
        out[i] = least
    return out
