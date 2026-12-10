# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: CoDe v1 (the prototype: pivot 8 mm, pad extension 0, convergence run_004) for the Isaac Lab tasks,
from design/output/stay_in_touch/hand/sit_hand_p8e0.json (design/scripts/stay_in_touch/make_sit_hand.py).

The export draws each four-bar link as one capsule in the finger's mid-plane. CoDe v1 (Onshape) has
- the driver links (export ``servo_link``, A'-B, turned by the PIP servo) on both sides of the finger: two plates at
  y = +-DRIVER_Y, DRIVER_T thick;
- the coupler (export ``driver_link``, A-B', kept clear of the PIP servo body by the optimization) in the middle: one
  plate COUPLER_T thick.
Plates are BAR_H high (the prototype's 6 mm bars, unbowed) and run pin to pin plus the pins' radius. The links'
capsules shrink to a placeholder (no contact); the plates are their colliders.

Variants (hand keys):
- V1  (M0): as built;
- V1C (M3): the pads extended across the 21.7 mm gap by L_PROX + L_DIST, face flush with the domed pad ends; the
  proximal and distal bodies stop colliding with each other (the extensions slide past each other).

    uv run python scripts/stay_in_touch/make_v1_hand.py
"""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / "design/output/stay_in_touch/hand/sit_hand_p8e0.json"
OUT = Path(__file__).resolve().parents[2] / "logs" / "stay_in_touch" / "hands"
FINGERS = ("index", "middle", "ring")
BAR_H, PIN_R = 6.0e-3, 4.0e-3
DRIVER_Y, DRIVER_T, COUPLER_T = 8.0e-3, 3.0e-3, 4.0e-3
L_PROX, L_DIST, CROWN = 11.0e-3, 11.0e-3, 1.0e-3


def plate(name, s, e, y, t):
    u = e - s
    L = float(np.linalg.norm(u))
    th = math.atan2(-u[2], u[0])
    c = (s + e) / 2
    c[1] += y
    return {"name": name, "center": c.tolist(), "quat_wxyz": [math.cos(th / 2), 0.0, math.sin(th / 2), 0.0],
            "half_extents": [L / 2 + PIN_R, t / 2, BAR_H / 2]}


def v1(d):
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    for f in FINGERS:
        for seg, plates in (("servo_link", [("driver_plate_l", +DRIVER_Y, DRIVER_T), ("driver_plate_r", -DRIVER_Y, DRIVER_T)]),
                            ("driver_link", [("coupler_plate", 0.0, COUPLER_T)])):
            b = bodies[f"{f}_{seg}"]
            cap = b["capsule"]
            s, e = np.array(cap["start"], float), np.array(cap["end"], float)
            b.setdefault("boxes", [])
            for nm, y, t in plates:
                b["boxes"].append(plate(f"{f}_{nm}", s, e, y, t))
            cap["radius"] = 2.0e-4  # placeholder: the plates collide
    d["code_v1"] = {"from": str(SRC.relative_to(ROOT)), "driver_links": "both sides (export servo_link, A'-B)",
                    "coupler": "middle (export driver_link, A-B')", "bar_h_mm": BAR_H * 1e3,
                    "driver_y_mm": DRIVER_Y * 1e3, "original_pads": [f"{f}_{s}_pad" for f in FINGERS
                                                                   for s in ("proximal", "distal")]}
    return d


def cover(d):
    d = copy.deepcopy(d)
    bodies = {b["name"]: b for b in d["bodies"]}
    for f in FINGERS:
        for seg, sign, L in (("proximal", +1, L_PROX), ("distal", -1, L_DIST)):
            b = bodies[f"{f}_{seg}"]
            pad = next(x for x in b["boxes"] if x["name"] == f"{f}_{seg}_pad")
            c = np.array(pad["center"], float)
            c[0] += sign * (pad["half_extents"][0] + L / 2)
            c[2] += CROWN / 2
            b["boxes"].append({"name": f"{f}_{seg}_bridge_pad", "center": c.tolist(), "quat_wxyz": pad["quat_wxyz"],
                               "half_extents": [L / 2, pad["half_extents"][1] - CROWN / 2, pad["half_extents"][2]]})
        d["collision"]["filtered_pairs"].append([f"{f}_proximal", f"{f}_distal"])
    d["code_v1"]["bridge_mm"] = [L_PROX * 1e3, L_DIST * 1e3]
    return d


def main() -> int:
    base = v1(json.loads(SRC.read_text()))
    OUT.mkdir(parents=True, exist_ok=True)
    for name, d in (("code_v1.json", base), ("code_v1_cont.json", cover(base))):
        (OUT / name).write_text(json.dumps(d, indent=1))
        print(OUT / name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
