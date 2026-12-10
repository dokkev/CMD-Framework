"""Clearance of CoDe v1's palm pad from the fingers and the thumb (user, 2026-12-10: the palm leaves a void where the
digits move, as the Atlas hand's palm does).

Every finger body's collision shapes and servo housings are swept over its joint range (MCP abduction -30..30,
flexion -10..100, PIP 0..120 through the four-bar table; the thumb's four joints over their limits), and a palm-pad
cell (2 mm grid over the footprint) is kept only if no swept point comes within ``CLEAR`` of the pad's slab.
:func:`palm_pad_boxes` merges the kept cells into boxes (in the pads' box convention)."""
from __future__ import annotations

import itertools
import math

import numpy as np

from code_isaaclab.assets.builders import servo_mesh

CLEAR = 0.002  # m, between a swept shape and the pad
CELL = 0.002


def _rot(axis, deg):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a); t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _tf(joint, deg):
    T = np.eye(4); R = _rot(joint["axis"], deg); a = np.asarray(joint["anchor"])
    T[:3, :3] = R; T[:3, 3] = a - R @ a
    return T


def _quat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def body_points(d, name):
    """(points (n, 3) in the hand frame at q = 0, radii (n,)) of a body's collision shapes and servo housings."""
    b = next(b for b in d["bodies"] if b["name"] == name)
    pts, rad = [], []
    c = b.get("capsule")
    if c and c["radius"] > 0.001:
        for s in np.linspace(0, 1, 9):
            pts.append((1 - s) * np.asarray(c["start"]) + s * np.asarray(c["end"])); rad.append(c["radius"])
    for box in b.get("boxes", []):
        R = _quat(box["quat_wxyz"]); h = np.asarray(box["half_extents"])
        for u in itertools.product((-1, 0, 1), repeat=3):
            pts.append(np.asarray(box["center"]) + R @ (h * np.asarray(u))); rad.append(0.0)
    for v in d.get("visuals", []):
        if v.get("body") == name and v.get("shape") == "servo":
            verts, _ = servo_mesh(d["servo"]["shape"])
            R = _quat(v["quat_wxyz"])
            for p in verts:
                pts.append(np.asarray(v["position"]) + R @ p); rad.append(0.0)
    return np.array(pts).reshape(-1, 3), np.array(rad)


def swept(d):
    J = {j["name"]: j for j in d["joints"]}
    out_p, out_r = [], []

    def add(T, pr):
        p, r = pr
        if len(p):
            out_p.append(p @ T[:3, :3].T + T[:3, 3]); out_r.append(r)

    for f in ("index", "middle", "ring"):
        fb = d["four_bar"][f]
        P = {k: body_points(d, f"{f}_{k}") for k in ("mcp", "proximal", "servo_link", "driver_link", "distal")}
        for aa in np.linspace(-30, 30, 7):
            Ta = _tf(J[f"{f}_aa"], aa)
            add(Ta, P["mcp"])
            for fe in np.linspace(-10, 100, 12):
                Tf = Ta @ _tf(J[f"{f}_fe"], fe)
                add(Tf, P["proximal"])
                for i in range(0, len(fb["pip_deg"]), 10):
                    if fb["pip_deg"][i] < 0:
                        continue
                    Ts = Tf @ _tf(J[f"{f}_pip_servo"], fb["ap_deg"][i])
                    add(Ts, P["servo_link"]); add(Tf @ _tf(J[f"{f}_a"], fb["a_deg"][i]), P["driver_link"])
                    add(Ts @ _tf(J[f"{f}_b"], fb["b_deg"][i]), P["distal"])
    P = {k: body_points(d, f"thumb_{k}") for k in ("cmc", "metacarpal", "proximal", "distal")}
    lim = lambda n: np.linspace(*J[n]["limits_deg"], 7)  # noqa: E731
    for ro in lim("thumb_ro"):
        T1 = _tf(J["thumb_ro"], ro); add(T1, P["cmc"])
        for raa in lim("thumb_raa"):
            T2 = T1 @ _tf(J["thumb_raa"], raa); add(T2, P["metacarpal"])
            for mcp in lim("thumb_mcp"):
                T3 = T2 @ _tf(J["thumb_mcp"], mcp); add(T3, P["proximal"])
                for ip in lim("thumb_ip"):
                    add(T3 @ _tf(J["thumb_ip"], ip), P["distal"])
    return np.concatenate(out_p), np.concatenate(out_r)


def free_cells(d, x, y, z_top, t):
    """Boolean grid (nx, ny) of cells clear of every swept point; cell centres."""
    p, r = swept(d)
    xs = np.arange(x[0] + CELL / 2, x[1], CELL); ys = np.arange(y[0] + CELL / 2, y[1], CELL)
    m = r + CLEAR
    inz = (p[:, 2] - m <= z_top) & (p[:, 2] + m >= z_top - t)
    p, m = p[inz], m[inz]
    free = np.ones((len(xs), len(ys)), bool)
    for i, cx in enumerate(xs):
        dx = np.maximum(np.abs(p[:, 0] - cx) - CELL / 2, 0)
        near = dx <= m
        if not near.any():
            continue
        for j, cy in enumerate(ys):
            dy = np.maximum(np.abs(p[near, 1] - cy) - CELL / 2, 0)
            if (np.hypot(dx[near], dy) <= m[near]).any():
                free[i, j] = False
    return free, xs, ys


def palm_pad_rect_cut(d, x, y, z_top, t, name="palm_pad", min_cells=20, round_to=0.002):
    """The pad as its footprint minus one rectangle per sizeable swept region (user, 2026-12-10: cut plain, generous
    rectangles): the bounding box of each connected blocked region of at least ``min_cells`` cells, rounded outward to
    ``round_to``. Smaller regions are ignored (here: the thumb CMC servo passing within the 2 mm margin, 0.5 mm clear of
    the pad's face). Returns boxes, the cut rectangles [(x0, x1, y0, y1)] and the covered fraction."""
    from scipy import ndimage
    free, xs, ys = free_cells(d, x, y, z_top, t)
    lab, n = ndimage.label(~free)
    cuts = []
    for k in range(1, n + 1):
        ii, jj = np.nonzero(lab == k)
        if len(ii) < min_cells:
            continue
        r = lambda v, f: f(v / round_to) * round_to  # noqa: E731
        cuts.append((max(x[0], r(xs[ii.min()] - CELL / 2, np.floor)), min(x[1], r(xs[ii.max()] + CELL / 2, np.ceil)),
                     max(y[0], r(ys[jj.min()] - CELL / 2, np.floor)), min(y[1], r(ys[jj.max()] + CELL / 2, np.ceil))))
    # rectangles of the footprint outside the cuts: split along x at the cuts' x edges, then along y within each slab
    xe = sorted({x[0], x[1], *[c[0] for c in cuts], *[c[1] for c in cuts]})
    rects = []
    for x0, x1 in zip(xe[:-1], xe[1:]):
        inside = sorted((c[2], c[3]) for c in cuts if c[0] < (x0 + x1) / 2 < c[1])
        y0 = y[0]
        for c0, c1 in inside + [(y[1], y[1])]:
            if c0 - y0 > 1e-6:
                rects.append([x0, x1, y0, c0])
            y0 = max(y0, c1)
    merged = []  # merge slabs with the same y span
    for rc in rects:
        for m in merged:
            if abs(m[1] - rc[0]) < 1e-9 and abs(m[2] - rc[2]) < 1e-9 and abs(m[3] - rc[3]) < 1e-9:
                m[1] = rc[1]; break
        else:
            merged.append(list(rc))
    boxes = [{"name": f"{name}{i}_pad", "center": [(a + b) / 2, (c + e) / 2, z_top - t / 2],
              "quat_wxyz": [0.707106781, -0.707106781, 0.0, 0.0], "half_extents": [(b - a) / 2, t / 2, (e - c) / 2]}
             for i, (a, b, c, e) in enumerate(merged)]
    area = sum((b - a) * (e - c) for a, b, c, e in merged) / ((x[1] - x[0]) * (y[1] - y[0]))
    return boxes, cuts, area


def palm_pad_boxes(d, x, y, z_top, t, name="palm_pad"):
    """Kept cells merged into boxes: per x row runs in y, then identical runs merged along x."""
    free, xs, ys = free_cells(d, x, y, z_top, t)
    runs = []
    for i in range(len(xs)):
        j = 0
        while j < len(ys):
            if free[i, j]:
                k = j
                while k + 1 < len(ys) and free[i, k + 1]:
                    k += 1
                runs.append((i, j, k)); j = k + 1
            else:
                j += 1
    rects = []  # [i0, i1, j0, j1]
    for i, j, k in runs:
        for rc in rects:
            if rc[1] == i - 1 and rc[2] == j and rc[3] == k:
                rc[1] = i; break
        else:
            rects.append([i, i, j, k])
    boxes = []
    for n, (i0, i1, j0, j1) in enumerate(sorted(rects, key=lambda r: -(r[1] - r[0] + 1) * (r[3] - r[2] + 1))):
        if (i1 - i0 + 1) * (j1 - j0 + 1) < 4:  # slivers under 4 cells
            continue
        x0, x1 = xs[i0] - CELL / 2, xs[i1] + CELL / 2; y0, y1 = ys[j0] - CELL / 2, ys[j1] + CELL / 2
        boxes.append({"name": f"{name}{n}_pad", "center": [(x0 + x1) / 2, (y0 + y1) / 2, z_top - t / 2],
                      "quat_wxyz": [0.707106781, -0.707106781, 0.0, 0.0],
                      "half_extents": [(x1 - x0) / 2, t / 2, (y1 - y0) / 2]})
    return boxes, free, xs, ys
