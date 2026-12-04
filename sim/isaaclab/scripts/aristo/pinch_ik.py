# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Pre-grasp pinch for the Jenga pull: index pad above, thumb pad below, both horizontal and facing, ``gap`` apart.

Solves joint3-6 (thumb MCP and IP, index MCP and PIP; joint1 = joint2 = 0 keep the thumb in the index's plane,
y = 41 mm), with the middle finger out of the pinch (the tasks curl it). Prints the joint values and the pinch centre in
the hand frame (``base_link``): the point midway between the two tactile frames, which the block's end centre is put
at. Tactile frames lie about 1.9 mm outside their pad (z out of the pad).

    uv run python scripts/aristo/pinch_ik.py [--gap_mm 22]
"""

from __future__ import annotations

import argparse
import json

import numpy as np
from scipy.optimize import least_squares

from code_isaaclab.assets.aristo import TIP_FRAMES, load


def fk(m, q: dict) -> dict:
    pose = {"base_link": np.eye(4)}
    pending = list(m["joints"])
    while pending:
        for j in list(pending):
            if j["parent"] in pose:
                T = pose[j["parent"]] @ j["T"]
                if j["type"] == "revolute":
                    a = q.get(j["name"], 0.0)
                    R = np.eye(4)
                    R[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
                    T = T @ R
                pose[j["child"]] = T
                pending.remove(j)
    return pose


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gap_mm", type=float, default=22.0, help="between the tactile frames (block 15 mm + 2 x 1.9 + clearance)")
    ap.add_argument("--centre_mm", type=float, nargs=3, default=None,
                    help="also hold the pinch centre here (hand frame, mm): a squeeze that does not move the block")
    a = ap.parse_args()
    m = load()
    gap = a.gap_mm * 1e-3
    fixed = {"joint1": 0.0, "joint2": 0.0, "joint7": -0.6, "joint8": 0.0}

    def frames(x):
        q = {**fixed, "joint3": x[0], "joint4": x[1], "joint5": x[2], "joint6": x[3]}
        pose = fk(m, q)
        return pose["index_distal_tactile"], pose["thumb_distal_tactile"]

    def res(x):
        Ti, Tt = frames(x)
        d = Ti[:3, 3] - Tt[:3, 3]
        w = 1.0 if a.centre_mm is not None else 10.0  # with a held centre the pads may tilt a little
        r = [w * (Ti[:3, 2] - [0, 0, -1]), w * (Tt[:3, 2] - [0, 0, 1]), 100 * (d - [0, 0, gap])]
        if a.centre_mm is not None:
            r.append(100 * ((Ti[:3, 3] + Tt[:3, 3]) / 2 - np.array(a.centre_mm) * 1e-3)[[0, 2]])
        return np.concatenate(r)

    best = None
    for x0 in ([-0.5, -0.5, 0.5, 0.5], [-0.8, -0.3, 0.3, 0.8], [-0.3, -1.0, 0.8, 0.2], [0.3, -1.5, 0.2, 1.0]):
        r = least_squares(res, x0, bounds=([-1.0472, -2.0944, -1.0472, -1.0472], [1.0472, 1.0472, 1.0472, 2.0944]))
        if best is None or r.cost < best.cost:
            best = r
    Ti, Tt = frames(best.x)
    q = {**fixed, "joint3": best.x[0], "joint4": best.x[1], "joint5": best.x[2], "joint6": best.x[3]}
    centre = (Ti[:3, 3] + Tt[:3, 3]) / 2
    out = {"joints": {k: float(v) for k, v in sorted(q.items())}, "pinch_centre_m": centre.tolist(), "gap_mm": a.gap_mm,
           "residual": float(best.cost), "index_tactile_m": Ti[:3, 3].tolist(), "thumb_tactile_m": Tt[:3, 3].tolist()}
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
