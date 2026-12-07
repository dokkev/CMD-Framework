"""Numba kernels of ``core.geometry.intervals``: the parts of a face that many
segments and disks hide, as merged intervals, in one call (2026-12-06).

The same closed forms and tolerances as ``segment_occluded_interval``,
``disk_occluded_interval`` and ``IntervalSet``'s merge, so the result is the
pure-Python one's.
"""

from __future__ import annotations

import math

import numpy as np
from numba import njit

INTERVAL_EPS = 1e-12
NORMAL_EPS = 1e-9


@njit(cache=True)
def occluded_intervals(f0, f1, normal, seg_start, seg_end, centers, radii):
    """Merged ``[lo, hi]`` rows (``(k, 2)``) of ``xi in [0, l]`` on the face
    ``f0 -> f1`` hidden along ``+normal`` by the segments ``seg_start[i] --
    seg_end[i]`` and the disks ``centers[j]`` of ``radii[j]``."""

    dx, dy = f1[0] - f0[0], f1[1] - f0[1]
    length = math.sqrt(dx * dx + dy * dy)
    count = seg_start.shape[0] + centers.shape[0]
    raw = np.empty((count, 2))
    if length <= INTERVAL_EPS:
        return raw[:0]
    tx, ty = dx / length, dy / length
    nx, ny = normal[0], normal[1]
    k = 0
    for i in range(seg_start.shape[0]):
        p0x, p0y = seg_start[i, 0] - f0[0], seg_start[i, 1] - f0[1]
        p1x, p1y = seg_end[i, 0] - f0[0], seg_end[i, 1] - f0[1]
        xi0, nu0 = p0x * tx + p0y * ty, p0x * nx + p0y * ny
        xi1, nu1 = p1x * tx + p1y * ty, p1x * nx + p1y * ny
        if nu0 <= NORMAL_EPS and nu1 <= NORMAL_EPS:
            continue
        if nu0 > 0.0 and nu1 > 0.0:
            lo, hi = min(xi0, xi1), max(xi0, xi1)
        elif nu0 > 0.0:
            cross = xi0 + nu0 / (nu0 - nu1) * (xi1 - xi0)
            lo, hi = min(xi0, cross), max(xi0, cross)
        else:
            cross = xi0 + (-nu0 / (nu1 - nu0)) * (xi1 - xi0)
            lo, hi = min(cross, xi1), max(cross, xi1)
        lo, hi = max(0.0, lo), min(length, hi)
        if math.isfinite(lo) and math.isfinite(hi) and hi - lo > INTERVAL_EPS:
            raw[k, 0], raw[k, 1] = lo, hi
            k += 1
    for j in range(centers.shape[0]):
        r = radii[j]
        if r <= INTERVAL_EPS:
            continue
        rx, ry = centers[j, 0] - f0[0], centers[j, 1] - f0[1]
        xi_c, nu_c = rx * tx + ry * ty, rx * nx + ry * ny
        if nu_c <= -r + NORMAL_EPS:
            continue
        half = r if nu_c > 0.0 else math.sqrt(max(r * r - nu_c * nu_c, 0.0))
        lo, hi = max(0.0, xi_c - half), min(length, xi_c + half)
        if math.isfinite(lo) and math.isfinite(hi) and hi - lo > INTERVAL_EPS:
            raw[k, 0], raw[k, 1] = lo, hi
            k += 1
    if k == 0:
        return raw[:0]
    found = raw[:k]
    # IntervalSet's order (by low, then high) and merge.
    order = np.argsort(found[:, 1], kind="mergesort")
    found = found[order]
    order = np.argsort(found[:, 0], kind="mergesort")
    found = found[order]
    merged = np.empty((k, 2))
    m = 0
    for i in range(k):
        a, b = found[i, 0], found[i, 1]
        if m > 0 and a <= merged[m - 1, 1] + INTERVAL_EPS:
            if b > merged[m - 1, 1]:
                merged[m - 1, 1] = b
        else:
            merged[m, 0], merged[m, 1] = a, b
            m += 1
    return merged[:m]


@njit(cache=True)
def arc_points(sx, sy, ex, ey, sagitta, segments):
    """``motion.arc_points`` (``segments + 1`` points; the chord's two ends for 0)."""

    cx, cy = ex - sx, ey - sy
    length = math.sqrt(cx * cx + cy * cy)
    if sagitta == 0.0 or length == 0.0:
        out = np.empty((2, 2))
        out[0, 0], out[0, 1], out[1, 0], out[1, 1] = sx, sy, ex, ey
        return out
    lx, ly = -cy / length, cx / length
    radius = (length * length / 4.0 + sagitta * sagitta) / (2.0 * abs(sagitta))
    shift = sagitta - math.copysign(radius, sagitta)
    ox, oy = (sx + ex) / 2.0 + lx * shift, (sy + ey) / 2.0 + ly * shift
    a0 = math.atan2(sy - oy, sx - ox)
    a1 = math.atan2(ey - oy, ex - ox)
    sweep = (a1 - a0 + math.pi) % (2.0 * math.pi) - math.pi
    if abs(sagitta) > radius:
        sweep -= math.copysign(2.0 * math.pi, sweep)
    out = np.empty((segments + 1, 2))
    for i in range(segments + 1):
        angle = a0 + sweep * (i / segments)
        out[i, 0] = ox + radius * math.cos(angle)
        out[i, 1] = oy + radius * math.sin(angle)
    return out


@njit(cache=True)
def bar_hidden(f0, f1, normal, start, end, width, sagitta, segments):
    """The merged intervals of the face ``f0 -> f1`` that one bar hides: an arc
    of ``sagitta`` (``arc_points``) as lines (``width`` 0) or as the capsules
    of its pieces (their two sides and end disks, ``motion.bar_occluders``)."""

    points = arc_points(start[0], start[1], end[0], end[1], sagitta, segments)
    count = points.shape[0] - 1
    if width <= 0.0:
        return occluded_intervals(f0, f1, normal, points[:-1], points[1:], np.empty((0, 2)), np.empty(0))
    half = width / 2.0
    seg_start = np.empty((2 * count, 2))
    seg_end = np.empty((2 * count, 2))
    k = 0
    for i in range(count):
        ax, ay = points[i + 1, 0] - points[i, 0], points[i + 1, 1] - points[i, 1]
        length = math.sqrt(ax * ax + ay * ay)
        if length > 0.0:
            sx, sy = -ay * half / length, ax * half / length
            seg_start[k, 0], seg_start[k, 1] = points[i, 0] + sx, points[i, 1] + sy
            seg_end[k, 0], seg_end[k, 1] = points[i + 1, 0] + sx, points[i + 1, 1] + sy
            seg_start[k + 1, 0], seg_start[k + 1, 1] = points[i, 0] - sx, points[i, 1] - sy
            seg_end[k + 1, 0], seg_end[k + 1, 1] = points[i + 1, 0] - sx, points[i + 1, 1] - sy
            k += 2
    radii = np.full(points.shape[0], half)
    return occluded_intervals(f0, f1, normal, seg_start[:k], seg_end[:k], points, radii)


@njit(cache=True)
def bars_hidden_total(f0, f1, normals, starts, ends, width, sagitta, segments):
    """The sum over rows of what one bar ``starts[i] -> ends[i]`` hides of the
    face ``f0[i] -> f1[i]`` (``measure(bar_hidden(...))``, in the rows' order;
    ``motion._hidden_mm`` in one call, 2026-12-07)."""

    total = 0.0
    for i in range(f0.shape[0]):
        total += measure(bar_hidden(f0[i], f1[i], normals[i], starts[i], ends[i], width, sagitta, segments))
    return total


@njit(cache=True)
def merge(intervals):
    """``IntervalSet``'s order and merge of the rows ``(k, 2)``."""

    k = intervals.shape[0]
    if k == 0:
        return intervals
    order = np.argsort(intervals[:, 1], kind="mergesort")
    found = intervals[order]
    order = np.argsort(found[:, 0], kind="mergesort")
    found = found[order]
    merged = np.empty((k, 2))
    m = 0
    for i in range(k):
        a, b = found[i, 0], found[i, 1]
        if m > 0 and a <= merged[m - 1, 1] + INTERVAL_EPS:
            if b > merged[m - 1, 1]:
                merged[m - 1, 1] = b
        else:
            merged[m, 0], merged[m, 1] = a, b
            m += 1
    return merged[:m]


@njit(cache=True)
def measure(intervals):
    total = 0.0
    for i in range(intervals.shape[0]):
        total += intervals[i, 1] - intervals[i, 0]
    return total
