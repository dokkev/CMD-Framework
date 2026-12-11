"""SiT Study 2: the sine-wave pad (W) as a standalone coupon on the shared 40 x 19 x 4 mm envelope.

Same construction as the full hand's V1W (``make_v1_hand.wave`` with the crest profile of ``finger_walk/env_cfg.py``):
wave z = a sin(2 pi x / lam) sin(2 pi y / lam), lam 8 mm, a 0.4 mm. A convex collider cannot have hollow troughs, so
the face is 2a max(0, sin sin): a flat base at trough level (its top 2a = 0.8 mm below the nominal face) and one dome
per positive crest, on a checkerboard of cells fitted to the pad (cell size <= lam / 2). Each crest is a 1.6 mm thick
dome piece (``PadProfile("wave", crown_mm=2a, crown_wid_mm=2a, dome_grid=(5, 5))``), its top at the nominal face
(z = 0) in the cell's middle and at trough level at the cell's edges; it overlaps the base below.

``python wave_pad.py`` prints the geometry check: crest count, cell size, hull vertex counts, heights, and the
deviation of the collider surface from the intended 2a max(0, sin sin) face."""
import os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv

MM = 1e-3
LAM, AMP = 8.0 * MM, 0.4 * MM
L, W, T = 2 * cv.HALF[0], 2 * cv.HALF[2], 2 * cv.HALF[1]  # 40, 19, 4 mm
RELIEF = 2 * AMP  # 0.8 mm


def cells():
    """Crest cells: (centre x, centre y, cell size x, cell size y) on the checkerboard (i + j even), as V1W."""
    nx, ny = int(np.ceil(L / (LAM / 2))), int(np.ceil(W / (LAM / 2)))
    cx, cy = L / nx, W / ny
    return [(-L / 2 + (i + 0.5) * cx, -W / 2 + (j + 0.5) * cy, cx, cy) for i in range(nx) for j in range(ny) if (i + j) % 2 == 0], (nx, ny, cx, cy)


def crest_points(cx, cy):
    """One crest dome's vertices in the pad frame (x along the length, y across, z up), centred at the origin, top at z = 0."""
    hy = RELIEF + 1e-7  # half thickness: the piece is 2 * RELIEF thick, as the hand's crest boxes
    prof = cv.ci.PadProfile("wave", crown_mm=RELIEF / MM, crown_wid_mm=RELIEF / MM, dome_grid=(5, 5))
    pts, _, _ = cv.ci.pad_mesh((cx / 2, hy, cy / 2), prof)
    pts = np.asarray(pts)[:, [0, 2, 1]]
    pts[:, 2] -= pts[:, 2].max()
    return pts


def intended_face(x, y):
    """The intended face height [m] relative to the nominal face (0 at crest tops, -RELIEF at trough level): the wave
    on the fitted cells (a half period per cell, as V1W fits the cells to the pad)."""
    _, (nx, ny, cx, cy) = cells()
    return RELIEF * np.maximum(0.0, np.sin(np.pi * (x + L / 2) / cx) * np.sin(np.pi * (y + W / 2) / cy)) - RELIEF


def add(builder, cfg, hydro, body=-1):
    """Add the W pad to a Newton builder (static, body -1). ``cfg(kind, mesh=False)`` makes shape configs."""
    import newton, warp as wp
    from scipy.spatial import ConvexHull
    base_h = T - RELIEF
    builder.add_shape_box(body, xform=wp.transform((0, 0, -RELIEF - base_h / 2), wp.quat_identity()), hx=L / 2, hy=W / 2, hz=base_h / 2, cfg=cfg("pad"))
    cs, _ = cells()
    for (x0, y0, cx, cy) in cs:
        p = crest_points(cx, cy) + np.array([x0, y0, 0.0])
        h = ConvexHull(p)
        m = newton.Mesh(p.astype(np.float32), h.simplices.astype(np.int32).ravel())
        if hydro: m.build_sdf(max_resolution=32, narrow_band_range=(-0.003, 0.003), margin=0.002)
        builder.add_shape_convex_hull(body, mesh=m, cfg=cfg("pad", mesh=True))
    return 1 + len(cs)


if __name__ == "__main__":
    from scipy.spatial import ConvexHull
    cs, (nx, ny, cx, cy) = cells()
    print(f"cells {nx} x {ny}, size {cx / MM:.2f} x {cy / MM:.2f} mm, crests {len(cs)}, base thickness {(T - RELIEF) / MM:.2f} mm, relief {RELIEF / MM:.2f} mm")
    p = crest_points(cx, cy); h = ConvexHull(p)
    print(f"crest hull vertices {len(h.vertices)} (limit 64), z range {p[:, 2].min() / MM:.3f} .. {p[:, 2].max() / MM:.3f} mm")
    # collider surface: max over the base top and the crest hulls' upper surfaces, sampled on a grid
    xs, ys = np.linspace(-L / 2, L / 2, 401), np.linspace(-W / 2, W / 2, 191)
    X, Y = np.meshgrid(xs, ys); Z = np.full_like(X, -RELIEF)
    eqs = h.equations
    for (x0, y0, _, _) in cs:
        lx, ly = X - x0, Y - y0
        inside = (np.abs(lx) <= cx / 2) & (np.abs(ly) <= cy / 2)
        # top of the convex hull at (lx, ly): min over upward facets of the plane height
        up = eqs[eqs[:, 2] > 1e-9]
        zt = np.min(np.stack([-(e[0] * lx + e[1] * ly + e[3]) / e[2] for e in up]), axis=0)
        Z = np.where(inside, np.maximum(Z, zt), Z)
    D = Z - intended_face(X, Y)
    print(f"max face height {Z.max() / MM:.3f} mm (nominal 0), min {Z.min() / MM:.3f} mm")
    print(f"collider minus intended face: mean {D.mean() / MM:+.3f} mm, RMS {np.sqrt((D ** 2).mean()) / MM:.3f} mm, max |dev| {np.abs(D).max() / MM:.3f} mm")
    print(f"face height at the pad centre {Z[95, 200] / MM:.3f} mm (centre lies on a cell corner)")
