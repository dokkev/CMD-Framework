"""How often does a power grasp put the contact on a pad's edge? A kinematic count on the Study 3 hands
(experimental; docs/experimental/contact_penetration.md).

For each hand, flexion q (every 2 deg from 10 to 120) and cylinder radius rho (8 to 30 mm): the cylinder tangent to
both pad faces (the proximal face, z = 0 in two_pad_drake's proximal face frame, and the distal face at q through the
closed four-bar). Its two tangent points are placed along each pad: on the face (more than delta from both ends), in
the edge zone (within delta of an end, inside the pad), or off the pad (past an end: the cylinder bears on the pad's
corner, or on the gap and the links beyond it). contact_press.py measures how the contact models fail in the edge zone
and past it.

    uv run python contact_exposure.py [--hands O MRM SK U] [--deltas 1 3]
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

import two_pad_drake as T

HANDS = {"O": "O", "CoDe": "mrmid_free", "Skeleton": "conv_e25", "Coverage": "U"}


def tangent_contacts(g, qs, th, q: float, rho: float):
    """(x along the proximal pad, x along the distal pad) of the cylinder of radius rho tangent to both faces, or None
    when the faces do not close around it (no palmar intersection)."""
    pads = g["pads"]
    p0 = T.reference_point(g, qs, th, q, pads["distal_start_mm"])
    p1 = T.reference_point(g, qs, th, q, pads["distal_end_mm"])
    u2 = (p1 - p0) / np.linalg.norm(p1 - p0)
    n2 = np.array([u2[1], -u2[0]])  # palmar normal of the distal face (u2 turned clockwise: +x -> -z)
    n1 = np.array([0.0, -1.0])
    A = np.array([n1, n2])
    if abs(np.linalg.det(A)) < 1e-6:
        return None
    c = np.linalg.solve(A, [rho, rho + p0 @ n2])
    t1, t2 = c - rho * n1, c - rho * n2
    return float(t1[0]), float(pads["distal_start_mm"] + (t2 - p0) @ u2)


def zone(x: float, lo: float, hi: float, delta: float) -> str:
    if x < lo or x > hi:
        return "off"
    return "edge" if min(x - lo, hi - x) < delta else "face"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--hands", nargs="+", default=list(HANDS))
    ap.add_argument("--deltas", type=float, nargs="+", default=[1.0, 3.0])
    ap.add_argument("--out", type=Path, default=Path("logs/contact_exposure.json"))
    args = ap.parse_args()
    qgrid = np.arange(10.0, 120.0 + 1e-9, 2.0)
    rgrid = np.arange(8.0, 30.0 + 1e-9, 1.0)
    out = {}
    for name in args.hands:
        g = T.finger_geometry(HANDS[name])
        qs, th = T.servo_table(g, 125.0)
        p = g["pads"]
        prox, dist = (p["proximal_start_mm"], p["proximal_end_mm"]), (p["distal_start_mm"], p["distal_end_mm"])
        samples = []
        for q in qgrid:
            for r in rgrid:
                tc = tangent_contacts(g, qs, th, math.radians(q), r)
                if tc is not None:
                    samples.append((float(q), float(r), *tc))
        res = {"pads": {"proximal": prox, "distal": dist, "thickness_mm": p["thickness_mm"]}, "n": len(samples)}
        for d in args.deltas:
            zs = [(zone(xp, *prox, d), zone(xd, *dist, d)) for _, _, xp, xd in samples]
            both_face = sum(a == "face" and b == "face" for a, b in zs) / len(zs)
            any_off = sum("off" in (a, b) for a, b in zs) / len(zs)
            any_edge = sum("edge" in (a, b) and "off" not in (a, b) for a, b in zs) / len(zs)
            res[f"delta_{d:g}"] = {"both_face": both_face, "edge_zone": any_edge, "off_pad": any_off,
                                   "prox_off": sum(a == "off" for a, _ in zs) / len(zs),
                                   "dist_off": sum(b == "off" for _, b in zs) / len(zs)}
            print(f"{name:9s} delta {d:g} mm: both on the face {100 * both_face:5.1f}%  edge zone {100 * any_edge:5.1f}%"
                  f"  off a pad {100 * any_off:5.1f}% (prox {100 * res[f'delta_{d:g}']['prox_off']:.1f}, "
                  f"dist {100 * res[f'delta_{d:g}']['dist_off']:.1f})  [{len(zs)} grasps]")
        res["samples"] = samples
        out[name] = res
    args.out.parent.mkdir(exist_ok=True)
    args.out.write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
