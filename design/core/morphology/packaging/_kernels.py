"""Compiled kernels of the packaging's planar geometry (numba).

Each kernel is the loop form of an array expression it replaced, with the
same arithmetic in the same order, so the numbers are the same; a batch of
samples runs in one compiled call instead of dozens of numpy calls on small
arrays (``tests/test_geometry_kernels.py``, ``tests/test_collision_reference.py``).

Sections: points and segments; convex polygons; servo footprints; one pair
of parts per sample (``assembly._gap``'s branches) and their batches; every
pair at once (:func:`pair_margins`); bars bowed as arcs.

Two packed arguments recur:

- ``foot``: a servo footprint, ``ServoFootprint.kernel_arguments()``:
  ``(pivot_x, pivot_z, forward_x, forward_z, side_x, side_z, radius, rear, front, cap)``.
- the MCP servo turning about ``O`` (``gaps.mcp_setup``): ``mcp`` =
  ``(reach, exact, slack, touching, signed, *foot)``; ``angles``: rows of
  the coarse, fine and depth turns' cosines and sines, ``sizes`` their
  lengths; and the servo's ``outline``.
"""

from __future__ import annotations

import math

import numpy as np
from numba import njit

# Points and segments ----------------------------------------------------------


@njit(cache=True, inline="always")
def _point_segment_squared(px, py, sx, sy, ex, ey):
    """The squared distance from a point to a segment (one root of the least
    of several is the least of their roots: the root is monotone and rounded)."""

    dx, dy = ex - sx, ey - sy
    length_squared = dx * dx + dy * dy
    t = ((px - sx) * dx + (py - sy) * dy) / length_squared if length_squared > 0.0 else 0.0
    t = min(max(t, 0.0), 1.0)
    nx, ny = px - (sx + t * dx), py - (sy + t * dy)
    return nx * nx + ny * ny


@njit(cache=True, inline="always")
def _point_segment(px, py, sx, sy, ex, ey):
    return math.sqrt(_point_segment_squared(px, py, sx, sy, ex, ey))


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


# Convex polygons ----------------------------------------------------------------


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
    """Signed separation of two convex polygons ``(m, 2)``, ``(k, 2)``: the most
    any edge normal of either separates their projections (negative: overlap depth)."""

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
    """:func:`_separation_one` per sample."""

    count = first.shape[0]
    out = np.empty(count)
    for i in range(count):
        out[i] = _separation_one(first[i], second[i])
    return out


@njit(cache=True, inline="always")
def _polygons_gap_one(first, second):
    """Gap between two convex polygons ``(m, 2)``, ``(k, 2)``, 0 when they touch
    or overlap: the least vertex-to-edge distance (a crossing ends it at 0)."""

    m, k = first.shape[0], second.shape[0]
    for p in range(m):
        if _inside(first[p, 0], first[p, 1], second):
            return 0.0
    for q in range(k):
        if _inside(second[q, 0], second[q, 1], first):
            return 0.0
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
    """:func:`_polygons_gap_one` per sample."""

    count = first.shape[0]
    out = np.empty(count)
    for i in range(count):
        out[i] = _polygons_gap_one(first[i], second[i])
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
def _pose(local, ox, oz, ex, ez, out):
    """``local`` ``(m, 2)`` points of a body placed at ``(ox, oz)`` along the unit
    ``(ex, ez)``: ``origin + x e + z n``, ``n = (-e_z, e_x)``."""

    for p in range(local.shape[0]):
        lx, lz = local[p, 0], local[p, 1]
        out[p, 0] = ox + lx * ex + lz * -ez
        out[p, 1] = oz + lx * ez + lz * ex


@njit(cache=True)
def pose_polygon(local, origin, axis):
    """``assembly.Poses.polygon`` for a moving body: ``local`` ``(m, 2)`` posed
    at each ``origin`` along each unit ``axis`` (``(n, 2)``), ``(n, m, 2)``."""

    out = np.empty((origin.shape[0], local.shape[0], 2))
    for i in range(origin.shape[0]):
        _pose(local, origin[i, 0], origin[i, 1], axis[i, 0], axis[i, 1], out[i])
    return out


@njit(cache=True, inline="always")
def _bounds(points):
    """A polygon's bounding box: ``low_x, low_z, high_x, high_z``."""

    lx, lz, hx, hz = np.inf, np.inf, -np.inf, -np.inf
    for p in range(points.shape[0]):
        lx, lz = min(lx, points[p, 0]), min(lz, points[p, 1])
        hx, hz = max(hx, points[p, 0]), max(hz, points[p, 1])
    return lx, lz, hx, hz


@njit(cache=True, inline="always")
def _box_gap(polygon, olx, olz, ohx, ohz):
    """The gap of a polygon's bounding box to the box ``[olx, ohx] x [olz, ohz]``
    (``assembly._gap``'s broad phase: a lower bound of the parts' gap)."""

    lx, lz, hx, hz = _bounds(polygon)
    return math.hypot(max(max(olx - hx, lx - ohx), 0.0), max(max(olz - hz, lz - ohz), 0.0))


# Servo footprints -------------------------------------------------------------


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
    ``cap`` about the shaft (a D-shaped body: ``front`` 0, ``cap`` the radius).

    The least of the box's and the disk's distances. A crossing of the box's
    edges, or an end inside the box, is 0 at once (the disk's distance is
    never below 0); the box's four corners take one root."""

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


@njit(cache=True, inline="always")
def _segment_to_footprint(x0, z0, x1, z1, foot):
    """:func:`_footprint_segment` of a linkage-plane segment (``foot``: the module's packed footprint)."""

    pivot_x, pivot_z, fx, fz, sx, sz = foot[0], foot[1], foot[2], foot[3], foot[4], foot[5]
    ax, az = x0 - pivot_x, z0 - pivot_z
    bx, bz = x1 - pivot_x, z1 - pivot_z
    return _footprint_segment(ax * fx + az * fz, ax * sx + az * sz, bx * fx + bz * fz, bx * sx + bz * sz,
                              foot[6], foot[7], foot[8], foot[9])


@njit(cache=True, inline="always")
def _polygon_to_footprint_one(polygon, foot):
    """A polygon's gap to a footprint, 0 when they touch or overlap."""

    if _inside(foot[0], foot[1], polygon):
        return 0.0
    least = np.inf
    m = polygon.shape[0]
    for a in range(m):
        b = (a + 1) % m
        least = min(least, _segment_to_footprint(polygon[a, 0], polygon[a, 1], polygon[b, 0], polygon[b, 1], foot))
    return least


@njit(cache=True)
def footprint_distance(start, end, foot):
    """Distance from each segment ``start[i] -> end[i]`` (linkage plane) to a footprint."""

    out = np.empty(len(start))
    for i in range(len(start)):
        out[i] = _segment_to_footprint(start[i, 0], start[i, 1], end[i, 0], end[i, 1], foot)
    return out


@njit(cache=True)
def polygon_to_footprint(polygons, foot):
    """:func:`_polygon_to_footprint_one` per sample."""

    out = np.empty(polygons.shape[0])
    for i in range(polygons.shape[0]):
        out[i] = _polygon_to_footprint_one(polygons[i], foot)
    return out


@njit(cache=True)
def _turned_edges_gap(outline, c, s, foot):
    """The least distance to a footprint of ``outline``'s edges turned by each
    ``(c, s)`` about ``O`` (``shapes.turn_points``)."""

    m = outline.shape[0]
    least = np.inf
    for t in range(len(c)):
        for a in range(m):
            b = (a + 1) % m
            least = min(least, _segment_to_footprint(
                c[t] * outline[a, 0] - s[t] * outline[a, 1], s[t] * outline[a, 0] + c[t] * outline[a, 1],
                c[t] * outline[b, 0] - s[t] * outline[b, 1], s[t] * outline[b, 0] + c[t] * outline[b, 1], foot))
    return least


@njit(cache=True)
def servo_pair_gap(pip_outline, pip_c, pip_s, mcp_outline, mcp_c, mcp_s, pip, mcp, signed, touching):
    """``Packaging.mcp_servo_gap_mm``: the PIP servo's edges turned by
    ``(pip_c, pip_s)`` against the MCP servo's footprint ``mcp`` and the MCP
    servo's turned by ``(mcp_c, mcp_s)`` against the PIP servo's ``pip``, the
    least; with ``signed``, a gap at most ``touching`` made negative by the
    least separation of the turned PIP servo and the MCP servo's outline."""

    gap = min(_turned_edges_gap(pip_outline, pip_c, pip_s, mcp), _turned_edges_gap(mcp_outline, mcp_c, mcp_s, pip))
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


# One pair of parts per sample (assembly._gap's branches) --------------------------
#
# ``broad``: parts of different bodies, whose bounding boxes more than ``band``
# apart report that box gap (the exact gap is beyond it). ``signed``: a gap at
# most ``apart`` (touching) made negative by the overlap's depth.


@njit(cache=True, inline="always")
def _polygon_pair_one(first, second, broad, band, signed, apart):
    if broad:
        olx, olz, ohx, ohz = _bounds(second)
        box = _box_gap(first, olx, olz, ohx, ohz)
        if box > band:
            return box
    gap = _polygons_gap_one(first, second)
    if signed and gap <= apart:
        depth = _separation_one(first, second)
        if depth < 0.0:
            gap = depth
    return gap


@njit(cache=True, inline="always")
def _polygon_disk_one(polygon, cx, cy, radius, broad, band):
    """(Signed by nature: the centre's distance less the radius.)"""

    if broad:
        box = _box_gap(polygon, cx - radius, cy - radius, cx + radius, cy + radius)
        if box > band:
            return box
    if _inside(cx, cy, polygon):
        return 0.0 - radius
    least = np.inf
    m = polygon.shape[0]
    for a in range(m):
        b = (a + 1) % m
        least = min(least, _point_segment_squared(cx, cy, polygon[a, 0], polygon[a, 1], polygon[b, 0], polygon[b, 1]))
    return math.sqrt(least) - radius


@njit(cache=True, inline="always")
def _polygon_footprint_one(polygon, outline, outline_box, broad, band, signed, apart, foot):
    """(``outline_box``: :func:`_bounds` of the footprint's ``outline``.)"""

    if broad:
        box = _box_gap(polygon, outline_box[0], outline_box[1], outline_box[2], outline_box[3])
        if box > band:
            return box
    gap = _polygon_to_footprint_one(polygon, foot)
    if signed and gap <= apart:
        depth = _separation_one(polygon, outline)
        if depth < 0.0:
            gap = depth
    return gap


@njit(cache=True, inline="always")
def _mcp_polygon_one(polygon, turned, mcp, angles, sizes, outline):
    """A polygon's least gap to the MCP servo over the MCP angles (the module's
    packed MCP servo; ``turned``: ``(m, 2)`` room). An edge farther than
    ``exact`` by the ``|p| - reach`` bound reports it; else the coarse angles,
    less ``slack``; else every angle. With ``signed``, a gap at most
    ``touching`` made negative by the least separation over the depth turns."""

    reach, exact, slack, touching, signed, foot = mcp[0], mcp[1], mcp[2], mcp[3], mcp[4] != 0.0, mcp[5:]
    m = polygon.shape[0]
    least = np.inf
    for a in range(m):
        b = (a + 1) % m
        x0, z0, x1, z1 = polygon[a, 0], polygon[a, 1], polygon[b, 0], polygon[b, 1]
        gap = _point_segment(0.0, 0.0, x0, z0, x1, z1) - reach
        if gap <= exact:
            for stage in range(2):  # 0: the coarse angles, 1: every angle
                nearest = np.inf
                for t in range(sizes[stage]):
                    c, s = angles[2 * stage, t], angles[2 * stage + 1, t]
                    nearest = min(nearest, _segment_to_footprint(c * x0 - s * z0, s * x0 + c * z0,
                                                                 c * x1 - s * z1, s * x1 + c * z1, foot))
                gap = nearest - slack if stage == 0 else nearest
                if gap > exact:
                    break
        least = min(least, gap)
    if signed and least <= touching:
        depth = np.inf
        for t in range(sizes[2]):
            c, s = angles[4, t], angles[5, t]
            for p in range(m):
                turned[p, 0] = c * polygon[p, 0] - s * polygon[p, 1]
                turned[p, 1] = s * polygon[p, 0] + c * polygon[p, 1]
            depth = min(depth, _separation_one(turned[:m], outline))
        if depth < 0.0:
            least = depth
    return least


@njit(cache=True)
def polygon_pair_gaps(first, second, broad, band, signed, apart):
    """Two posed convex polygons' gap per sample (``(n, m, 2)``, ``(n, k, 2)``)."""

    out = np.empty(first.shape[0])
    for i in range(first.shape[0]):
        out[i] = _polygon_pair_one(first[i], second[i], broad, band, signed, apart)
    return out


@njit(cache=True)
def polygon_disk_gaps(count, polygons, centers, radius, broad, band):
    """A polygon's gap to a disk at ``count`` samples: ``polygons`` ``(n, m, 2)``
    and ``centers`` ``(n, 2)``, or one row of either for a part that does not move."""

    out = np.empty(count)
    for i in range(count):
        j = 0 if centers.shape[0] == 1 else i
        out[i] = _polygon_disk_one(polygons[0 if polygons.shape[0] == 1 else i], centers[j, 0], centers[j, 1],
                                   radius, broad, band)
    return out


@njit(cache=True)
def polygon_footprint_gaps(count, polygons, outline, broad, band, signed, apart, foot):
    """A polygon's gap to a servo footprint (its ``outline``) at ``count``
    samples: ``polygons`` ``(n, m, 2)``, or one row for a part that does not move."""

    outline_box = _bounds(outline)
    out = np.empty(count)
    for i in range(count):
        out[i] = _polygon_footprint_one(polygons[0 if polygons.shape[0] == 1 else i], outline, outline_box,
                                        broad, band, signed, apart, foot)
    return out


@njit(cache=True)
def mcp_polygon_gaps(polygons, mcp, angles, sizes, outline):
    """Each polygon's least gap to the MCP servo over the MCP angles (:func:`_mcp_polygon_one`)."""

    out = np.empty(polygons.shape[0])
    turned = np.empty((polygons.shape[1], 2))
    for i in range(polygons.shape[0]):
        out[i] = _mcp_polygon_one(polygons[i], turned, mcp, angles, sizes, outline)
    return out


# Every pair at once -------------------------------------------------------------

POLY_POLY, POLY_DISK, POLY_FOOT, DISK_DISK, DISK_FOOT, PALM_POLY = range(6)
"""The pair kinds :func:`pair_margins` takes: ``assembly._gap``'s branches,
the parts in its order (a polygon before a disk before a footprint)."""


@njit(cache=True)
def pair_margins(kinds, firsts, seconds, broads, clearances, snap, tolerance, band, signed, apart,
                 poly_local, poly_size, poly_body, origins, axes, points, disk_point, disk_radius,
                 feet, foot_outline, foot_size, mcp, angles, sizes, mcp_outline):
    """Every pair's margin at every sample, ``(pairs, count)``: each pair's
    gap (by its kind; its parts' indices ``firsts``, ``seconds``; ``broads``)
    less its clearance, a margin within ``tolerance`` of 0 made 0 with ``snap``.

    The parts, in ``assembly``'s part table: polygons ``poly_local[p, :poly_size[p]]``
    in their body's frame, posed at ``origins[b]`` along ``axes[b]``
    (``(count, 2)``) when their body ``b = poly_body[p]`` moves (-1: fixed);
    disks of ``disk_radius`` on ``points[disk_point[d]]`` (``(count, 2)``);
    footprints ``feet[f]`` (packed) with their outlines; and the palm's MCP
    servo (packed) against a moving polygon (``PALM_POLY``: no second part)."""

    count = points.shape[1]
    posed = np.empty((poly_local.shape[0], count, poly_local.shape[1], 2))
    for p in range(poly_local.shape[0]):
        b = poly_body[p]
        if b >= 0:
            for i in range(count):
                _pose(poly_local[p, :poly_size[p]], origins[b, i, 0], origins[b, i, 1], axes[b, i, 0],
                      axes[b, i, 1], posed[p, i])
    turned = np.empty((poly_local.shape[1], 2))
    out = np.empty((len(kinds), count))
    for r in range(len(kinds)):
        kind, a, b, broad = kinds[r], firsts[r], seconds[r], broads[r]
        if kind == POLY_FOOT:
            outline = foot_outline[b, :foot_size[b]]
            outline_box = _bounds(outline)
        for i in range(count):
            if kind == DISK_DISK:
                p0, p1 = points[disk_point[a], i], points[disk_point[b], i]
                gap = math.hypot(p0[0] - p1[0], p0[1] - p1[1]) - (disk_radius[a] + disk_radius[b])
            elif kind == DISK_FOOT:
                c = points[disk_point[a], i]
                gap = _segment_to_footprint(c[0], c[1], c[0], c[1], feet[b]) - disk_radius[a]
            else:
                polygon = posed[a, i, :poly_size[a]] if poly_body[a] >= 0 else poly_local[a, :poly_size[a]]
                if kind == POLY_POLY:
                    other = posed[b, i, :poly_size[b]] if poly_body[b] >= 0 else poly_local[b, :poly_size[b]]
                    gap = _polygon_pair_one(polygon, other, broad, band, signed, apart)
                elif kind == POLY_DISK:
                    c = points[disk_point[b], i]
                    gap = _polygon_disk_one(polygon, c[0], c[1], disk_radius[b], broad, band)
                elif kind == POLY_FOOT:
                    gap = _polygon_footprint_one(polygon, outline, outline_box, broad, band, signed, apart, feet[b])
                else:  # PALM_POLY
                    gap = _mcp_polygon_one(polygon, turned, mcp, angles, sizes, mcp_outline)
            margin = gap - clearances[r]
            if snap and abs(margin) < tolerance:
                margin = 0.0
            out[r, i] = margin
    return out


# Bars bowed as arcs ---------------------------------------------------------------


@njit(cache=True)
def _arc_to_footprint(x0, z0, x1, z1, sagitta, segments, foot):
    """The least distance to a footprint of the arc ``(x0, z0) -> (x1, z1)`` in
    ``segments`` pieces, 0 once a piece touches. The points are
    ``core.geometry._occlusion_kernels.arc_points``', each turned from the last
    by the step (3 trig calls an arc, not 2 per point; equal to ~1e-13 mm)."""

    cx, cz = x1 - x0, z1 - z0
    length = math.sqrt(cx * cx + cz * cz)
    if sagitta == 0.0 or length == 0.0:
        return _segment_to_footprint(x0, z0, x1, z1, foot)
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
        least = min(least, _segment_to_footprint(lx, lz, qx, qz, foot))
        if least <= 0.0:
            return least
        lx, lz = qx, qz
    return least


@njit(cache=True)
def arcs_footprint_distance(a, ends, sagittas, segments, foot):
    """Per sagitta, the least distance to a footprint of the arcs from ``a`` to
    each of ``ends`` (``segments`` pieces), 0 once one touches or overlaps it.

    An arc of sagitta ``s`` no longer than half its chord lies within ``|s|``
    of the chord, so it is no nearer than the chord's distance less ``|s|``
    (the distance moves by at most what the point does): the ends are taken
    nearest chord first, and once that bound passes the least so far, no
    later arc can lower it."""

    n = ends.shape[0]
    chord = np.empty(n)
    shortest = np.inf
    for i in range(n):
        chord[i] = _segment_to_footprint(a[0], a[1], ends[i, 0], ends[i, 1], foot)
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
            least = min(least, _arc_to_footprint(a[0], a[1], ends[i, 0], ends[i, 1], sagittas[k], segments, foot))
            if least <= 0.0:
                break
        out[k] = least
    return out
