"""Stay in Touch: the CoDe hand's finger (index, hand O and variants) as a planar section, posed at any PIP flexion
from the description's four-bar table, for designing a continuous pad (bridge) on the full hand and checking where an
approaching object meets rigid structure first.

Hand frame x-z (mm): pads face -z (the object side). Bodies: proximal (fixed), driver_link (angle a about joint A),
servo_link (angle ap about the servo axis), distal (ap about the servo axis then b about joint B). Rigid parts are the
description's capsules; pads are its boxes; the optional bridge is two boxes in the pads' plane, one on each phalanx
(``bridge=(L_prox, L_dist)`` mm, extending the proximal pad forward and the distal pad backward; they may overlap and
are not collided with each other).

    uv run python hand_section.py [--hand <description.json>] [--bridge 7 7]
"""
from __future__ import annotations

import argparse
import json
import math
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HAND_O = ROOT / "design/output/sim/study3/hands/cfl_q120_h3to7_h0.json"
F = "index"


@lru_cache(maxsize=8)
def _desc(path=str(HAND_O)):
    return json.loads(Path(path).read_text())


def _rot(th_deg):
    """Rotation about +y by th (flexion positive) in x-z: x' = x c + z s, z' = -x s + z c."""
    t = math.radians(th_deg)
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, s], [-s, c]])


def _xz(v):
    return np.array([v[0], v[2]]) * 1e3


def finger(path=str(HAND_O)):
    """Static description of the index finger: joints, capsules, pads (x-z mm, hand frame at zero)."""
    d = _desc(path)
    J = {j["name"]: j for j in d["joints"]}
    body = {b["name"]: b for b in d["bodies"]}
    caps, pads = {}, {}
    for bn in ("proximal", "servo_link", "driver_link", "distal"):
        b = body[f"{F}_{bn}"]
        c = b["capsule"]
        caps[bn] = (_xz(c["start"]), _xz(c["end"]), c["radius"] * 1e3)
        for bx in b.get("boxes", []):
            if bx["name"].endswith("_pad"):
                cx = _xz(bx["center"])
                he = np.array(bx["half_extents"]) * 1e3  # x along, y thickness (rotated into z), z width
                pads[bn] = (cx, he[0], he[1])
    return {"A": _xz(J[f"{F}_a"]["anchor"] if "anchor" in J[f"{F}_a"] else body[f"{F}_driver_link"]["origin"]),
            "S": _xz(body[f"{F}_servo_link"]["origin"]), "B": _xz(body[f"{F}_distal"]["origin"]),
            "caps": caps, "pads": pads, "table": d["four_bar"][F]}


def angles(q, path=str(HAND_O)):
    t = finger(path)["table"]
    return {k: float(np.interp(q, t["pip_deg"], t[k])) for k in ("a_deg", "ap_deg", "b_deg")}


def transforms(q, path=str(HAND_O)):
    """{body: (R, t)}: p_q = R p_0 + t (mm)."""
    f, a = finger(path), angles(q, path)
    out = {"proximal": (np.eye(2), np.zeros(2))}
    Ra = _rot(a["a_deg"])
    out["driver_link"] = (Ra, f["A"] - Ra @ f["A"])
    Rs = _rot(a["ap_deg"])
    out["servo_link"] = (Rs, f["S"] - Rs @ f["S"])
    Rb = _rot(a["b_deg"])
    # distal: about B (in the servo link's frame) by b, then the servo link's motion
    R = Rs @ Rb
    t = Rs @ (f["B"] - Rb @ f["B"]) + (f["S"] - Rs @ f["S"])
    out["distal"] = (R, t)
    return out


def rect(center, hx, hz):
    return np.array([center + [-hx, -hz], center + [hx, -hz], center + [hx, hz], center + [-hx, hz]])


SLEEVE_BODIES = ("driver_link", "servo_link")


def parts(q, bridge=None, path=str(HAND_O), sleeve=0.0):
    """[(name, kind, geometry)] at q: ('quad', (4, 2)) for pads / bridge, ('capsule', p0, p1, r) for rigid links;
    ``sleeve`` (mm) wraps the four-bar bars (driver and servo links) in an elastomer capsule that much thicker."""
    f, T = finger(path), transforms(q, path)
    out = []
    for bn, (p0, p1, r) in f["caps"].items():
        R, t = T[bn]
        out.append((f"{bn}_cap", "rigid", ("capsule", R @ p0 + t, R @ p1 + t, r)))
        if sleeve > 0 and bn in SLEEVE_BODIES:
            out.append((f"{bn}_sleeve", "pad", ("capsule", R @ p0 + t, R @ p1 + t, r + sleeve)))
    for bn, (c, hx, hz) in f["pads"].items():
        R, t = T[bn]
        out.append((f"{bn}_pad", "pad", ("quad", rect(c, hx, hz) @ R.T + t)))
    if bridge:
        (cp, hxp, hzp), (cd, hxd, hzd) = f["pads"]["proximal"], f["pads"]["distal"]
        Lp, Ld = bridge
        if Lp > 0:
            c = np.array([cp[0] + hxp + Lp / 2, cp[1]])
            out.append(("bridge_p", "pad", ("quad", rect(c, Lp / 2, hzp))))
        if Ld > 0:
            R, t = T["distal"]
            c = np.array([cd[0] - hxd - Ld / 2, cd[1]])
            out.append(("bridge_d", "pad", ("quad", rect(c, Ld / 2, hzd) @ R.T + t)))
    return out


def _disk_hits(geom, c, r):
    if geom[0] == "capsule":
        p0, p1, rr = geom[1], geom[2], geom[3]
        u = p1 - p0
        s = np.clip(np.dot(c - p0, u) / max(np.dot(u, u), 1e-12), 0, 1)
        return float(rr + r - np.linalg.norm(c - (p0 + s * u)))
    quad = geom[1]
    # signed distance from c to the convex quad (positive outside), then overlap = r - distance
    inside = True
    dmin = 1e9
    for i in range(4):
        a, b = quad[i], quad[(i + 1) % 4]
        e = b - a
        s = np.clip(np.dot(c - a, e) / np.dot(e, e), 0, 1)
        dmin = min(dmin, np.linalg.norm(c - (a + s * e)))
        n = np.array([e[1], -e[0]])
        if np.dot(n, quad.mean(0) - a) > 0:
            n = -n
        if np.dot(c - a, n) > 0:
            inside = False
    return float(r + dmin) if inside else float(r - dmin)


def crease(q, path=str(HAND_O)):
    """The approach into the crease at q: the point between the pad ends (mm) and the direction into the finger
    (minus the bisector of the two pads' outward normals)."""
    f, T = finger(path), transforms(q, path)
    (cp, hxp, hzp), (cd, hxd, hzd) = f["pads"]["proximal"], f["pads"]["distal"]
    R, t = T["distal"]
    pe = np.array([cp[0] + hxp, cp[1] - hzp])
    de = R @ np.array([cd[0] - hxd, cd[1] - hzd]) + t
    n = np.array([0.0, -1.0]) + R @ np.array([0.0, -1.0])
    return (pe + de) / 2, -n / np.linalg.norm(n)


def first_hit(q, x, r, bridge=None, path=str(HAND_O), sleeve=0.0):
    """A disk of radius r approaching the crease along its direction, on the line offset by x (mm, across the
    approach): the kind and name of the first part it touches, and the travel position (mm)."""
    P = parts(q, bridge, path, sleeve)
    c0, d = crease(q, path)
    lo, hi = -80.0, 40.0  # positions along d of the centre (start far on the object side)
    base = c0 + x * np.array([d[1], -d[0]])
    hit = lambda s: [(n, k) for n, k, g in P if _disk_hits(g, base + s * d, r) > 0]  # noqa: E731
    s = lo
    while s < hi and not hit(s):
        s += 0.25
    if s >= hi:
        return None, None, None
    a, b = s - 0.25, s
    for _ in range(25):
        m = (a + b) / 2
        a, b = (a, m) if hit(m) else (m, b)
    hs = hit(b)
    rig = [n for n, k in hs if k == "rigid"]
    return ("rigid" if rig else "pad"), (rig[0] if rig else hs[0][0]), b


def exposure(q, r, bridge=None, path=str(HAND_O), xs=None, sleeve=0.0):
    """Share of approach lines (offsets -20..20 mm across the crease approach) where the disk meets rigid structure
    first, and the list."""
    xs = np.arange(-20.0, 20.01, 0.5) if xs is None else xs
    res = [first_hit(q, x, r, bridge, path, sleeve) for x in xs]
    rig = [(x, h[1]) for x, h in zip(xs, res) if h[0] == "rigid"]
    return len(rig) / len(xs), rig


def protrusion(q, bridge, path=str(HAND_O)):
    """How far (mm) each bridge box's corners stick out in front of (towards the object, -z normal) the other
    phalanx's pad face plane, restricted to that pad's extent; 0 when hidden."""
    if not bridge:
        return 0.0
    P = {n: g for n, _, g in parts(q, bridge, path)}
    worst = 0.0
    for br, pad in (("bridge_p", "distal_pad"), ("bridge_d", "proximal_pad")):
        if br not in P:
            continue
        quad = P[pad][1]
        # the pad's object-side face: the edge whose outward normal points most to -z (rotated with the pad)
        best = None
        for i in range(4):
            a, b = quad[i], quad[(i + 1) % 4]
            e = b - a
            n = np.array([e[1], -e[0]]) / np.linalg.norm(e)
            if np.dot(n, quad.mean(0) - a) > 0:
                n = -n
            if best is None or n[1] < best[2][1]:
                best = (a, b, n)
        a, b, n = best
        u = (b - a) / np.linalg.norm(b - a)
        for p in P[br][1]:
            s = np.dot(p - a, u)
            if -1.0 <= s <= np.linalg.norm(b - a) + 1.0:
                worst = max(worst, float(np.dot(p - a, n)))
    return worst


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hand", default=str(HAND_O))
    ap.add_argument("--bridge", type=float, nargs=2, default=None)
    ap.add_argument("--sleeve", type=float, default=0.0)
    args = ap.parse_args()
    for q in (0, 30, 60, 90, 105, 120):
        line = f"q {q:3d}"
        for r in (3, 5, 10):
            sh, rig = exposure(q, r, tuple(args.bridge) if args.bridge else None, args.hand, sleeve=args.sleeve)
            parts_ = sorted({n for _, n in rig})
            line += f" | r{r}: rigid first {100 * sh:4.0f}% {parts_}"
        if args.bridge:
            line += f" | protrusion {protrusion(q, tuple(args.bridge), args.hand):.2f} mm"
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
