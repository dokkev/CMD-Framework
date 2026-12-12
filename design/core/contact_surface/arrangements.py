"""SiT Study 3: bump arrangements on the 40 x 19 mm pad at a matched feature budget (same radius, relief, base and
envelope as S6), as explicit centres for ``PadGeometry(arrangement="explicit")``.

Every arrangement keeps each bump's base footprint (radius sqrt(R^2 - (R - relief)^2)) inside the pad and the centres
at least ``min_gap_mm`` apart. Candidates (Study 3 B/D):
- ``grid``: square lattice at the pitch;
- ``staggered``: S6's layout (rows offset by half a pitch);
- ``jitter``: the grid with each centre moved uniformly by up to +-``jitter`` (seeded);
- ``halton``: a quasi-uniform (Halton 2, 3) point set of the same count;
- ``edge``: half the bumps on a ring along the usable boundary, half on an inner grid (boundary-weighted);
- ``rotated``: a square lattice rotated by ``angle_deg``: no row of bumps is parallel to an axis-aligned object edge
  (Study 2 E4: S6's worst position puts a whole row under the object's edge).
"""

from __future__ import annotations

import numpy as np

from core.contact_surface.spec import CollisionSpec, PadGeometry, PadSpec

R, RELIEF = 1.5, 0.8
FOOT = float(np.sqrt(R ** 2 - (R - RELIEF) ** 2))  # 1.33 mm
XMAX, YMAX = 20.0 - FOOT - 0.2, 9.5 - FOOT - 0.2


def _inside(p):
    return abs(p[0]) <= XMAX and abs(p[1]) <= YMAX


def _trim(pts, n):
    """The n points closest to the pad centre (ties broken by x then y), symmetric enough for a centred object."""
    pts = sorted(pts, key=lambda p: (round(p[0] ** 2 / 4 + p[1] ** 2, 6), p[0], p[1]))
    return pts[:n]


def lattice(pitch, angle_deg=0.0, stagger=False, offset=(0.0, 0.0)):
    a = np.radians(angle_deg); c, s = np.cos(a), np.sin(a); out = []
    for j in range(-12, 13):
        for i in range(-12, 13):
            u = (i + (0.5 if stagger and j % 2 else 0.0)) * pitch + offset[0]; v = j * pitch + offset[1]
            p = (c * u - s * v, s * u + c * v)
            if _inside(p):
                out.append((round(p[0], 4), round(p[1], 4)))
    return out


def halton(n, b):
    out = []
    for i in range(1, n + 1):
        f, r, k = 1.0, 0.0, i
        while k:
            f /= b; r += f * (k % b); k //= b
        out.append(r)
    return np.array(out)


def arrangement(kind, n=20, pitch=6.0, angle_deg=20.0, jitter=1.5, seed=0, min_gap_mm=3.0):
    if kind == "grid":  # 7 x 3 at pitch 6 less the centre bump: 20, mirror-symmetric, the pad centre between bumps as in S6
        pts = [p for p in lattice(pitch) if not (abs(p[0]) < 1e-9 and abs(p[1]) < 1e-9)]
    elif kind == "staggered":
        pts = lattice(pitch, stagger=True, offset=(pitch / 2, 0.0))
    elif kind == "rotated":
        f = 1.0
        while len(pts := lattice(pitch * f, angle_deg=angle_deg, offset=(pitch * f / 2, pitch * f / 2))) < n:
            f -= 0.01
    elif kind == "jitter":
        rng = np.random.default_rng(seed); pts = []
        for p in lattice(pitch):
            for _ in range(50):
                q = (p[0] + rng.uniform(-jitter, jitter), p[1] + rng.uniform(-jitter, jitter))
                if _inside(q) and all(np.hypot(q[0] - r[0], q[1] - r[1]) >= min_gap_mm for r in pts):
                    pts.append((round(q[0], 4), round(q[1], 4))); break
    elif kind == "halton":
        hx, hy = halton(400, 2), halton(400, 3); gap = 0.75 * pitch; pts = []
        while len(pts) < n:  # greedy Halton points at least ``gap`` apart; relax the gap until n fit
            pts = []
            for x, y in zip(hx, hy):
                q = ((2 * x - 1) * XMAX, (2 * y - 1) * YMAX)
                if all(np.hypot(q[0] - r[0], q[1] - r[1]) >= gap for r in pts):
                    pts.append((round(q[0], 4), round(q[1], 4)))
                if len(pts) == n:
                    break
            gap -= 0.05
    elif kind == "s6_edgerow":  # Study 4B redesign: S6 plus a staggered row at each long edge (y = +-YMAX), diagnosis U1
        base = lattice(pitch, stagger=True, offset=(pitch / 2, 0.0))
        rows = [(round(x, 4), sy * round(YMAX, 4)) for sy in (-1, 1) for x in np.arange(-15.0, 15.1, pitch)]
        pts = base + rows; n = len(pts)
    elif kind == "edge":
        ring = [(x, sy * YMAX) for x in np.linspace(-XMAX, XMAX, 5) for sy in (-1, 1)]
        inner = [(x, 0.0) for x in np.linspace(-15, 15, 6)] + [(x, sy * 3.5) for x in (-6.0, 6.0) for sy in (-1, 1)]
        pts = [(round(p[0], 4), round(p[1], 4)) for p in ring + inner]
    else:
        raise ValueError(kind)
    pts = _trim(pts, n) if len(pts) > n else pts
    if len(pts) != n:
        raise ValueError(f"{kind}: {len(pts)} bumps, not {n}")
    return tuple(sorted((float(p[0]), float(p[1])) for p in pts))


def spec(kind, **kw) -> PadSpec:
    c = arrangement(kind, **kw)
    g = PadGeometry("bump", bump_radius_mm=R, relief_mm=RELIEF, pitch_mm=kw.get("pitch", 6.0), arrangement="explicit", bump_centres_mm=c)
    return PadSpec(f"s3_{kind}" + "".join(f"_{k}{v:g}" for k, v in sorted(kw.items())), g, CollisionSpec("primitive_array"))
