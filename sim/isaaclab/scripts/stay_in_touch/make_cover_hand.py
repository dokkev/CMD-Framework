# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: hand OC, the original hand O with a continuous pad over each PIP joint, as a description JSON for the
Isaac Lab tasks (registered as hand key "OC").

The joint's cover, designed on the planar finger (sim/drake/hand_section.py; docs/experimental/stay_in_touch,
section 13), for index, middle and ring:

- a bridge: two pad boxes in the pads' plane, one extending the proximal pad forward by L_PROX and one extending the
  distal pad backward by L_DIST (11.4 mm gap at extension; they slide past each other under the pad faces as the
  finger flexes, so the proximal and distal bodies no longer collide with each other: the pads never meet in the
  0-120 deg range anyway);
- sleeves: a pad box around each four-bar bar (driver and servo link capsules), SLEEVE mm thicker than the bar, which
  otherwise leaves the pads' envelope at 90-120 deg flexion.

All new boxes end in ``_pad`` (pad friction and contact class); the tasks keep their pad profile on the six original
pads only (the new ones stay flat boxes).

    uv run python scripts/stay_in_touch/make_cover_hand.py              # OC: bridge and sleeves (M3)
    uv run python scripts/stay_in_touch/make_cover_hand.py --no-sleeve  # OB: the pads extended only (M1)
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
SRC = ROOT / "design/output/sim/study3/hands/cfl_q120_h3to7_h0.json"
OUT = Path(__file__).resolve().parents[2] / "logs" / "stay_in_touch" / "hands" / "cfl_q120_h3to7_h0_cover.json"
L_PROX, L_DIST, SLEEVE = 6.0e-3, 6.0e-3, 2.0e-3
CROWN = 1.0e-3  # the tasks' domed pads end 1 mm below their middle: the bridge is that much thinner, on the same mount,
# so its face is flush with the pad ends (a bridge at the nominal face height left a 1 mm ridge that stopped the walk)
FINGERS = ("index", "middle", "ring")
ORIGINAL_PADS = tuple(f"{f}_{s}_pad" for f in FINGERS for s in ("proximal", "distal"))


def main() -> int:
    import sys
    global SLEEVE
    sleeve = "--no-sleeve" not in sys.argv
    out = OUT if sleeve else OUT.with_name("cfl_q120_h3to7_h0_extended.json")
    if "--sleeve-mm" in sys.argv:  # a test variant, written next to OC
        SLEEVE = float(sys.argv[sys.argv.index("--sleeve-mm") + 1]) * 1e-3
        out = OUT.with_name(f"cfl_q120_h3to7_h0_cover_s{SLEEVE * 1e3:g}.json")
    d = json.loads(SRC.read_text())
    bodies = {b["name"]: b for b in d["bodies"]}
    for f in FINGERS:
        for seg, sign, L in (("proximal", +1, L_PROX), ("distal", -1, L_DIST)):
            b = bodies[f"{f}_{seg}"]
            pad = next(x for x in b["boxes"] if x["name"] == f"{f}_{seg}_pad")
            hx = pad["half_extents"][0]
            c = np.array(pad["center"], float)
            c[0] += sign * (hx + L / 2)  # pads lie along the hand's x at the geometric zero (rotation about x only)
            c[2] += CROWN / 2  # towards the mount (the pads face -z): same mounting face, face lowered by CROWN
            b["boxes"].append({"name": f"{f}_{seg}_bridge_pad", "center": c.tolist(), "quat_wxyz": pad["quat_wxyz"],
                               "half_extents": [L / 2, pad["half_extents"][1] - CROWN / 2, pad["half_extents"][2]]})
        for seg in (("driver_link", "servo_link") if sleeve else ()):
            b = bodies[f"{f}_{seg}"]
            cap = b["capsule"]
            s, e = np.array(cap["start"], float), np.array(cap["end"], float)
            u = e - s
            L = float(np.linalg.norm(u))
            th = math.atan2(-u[2], u[0])  # rotation about +y taking x to the bar's direction
            r = cap["radius"] + SLEEVE
            b.setdefault("boxes", []).append({
                "name": f"{f}_{seg}_sleeve_pad", "center": ((s + e) / 2).tolist(),
                "quat_wxyz": [math.cos(th / 2), 0.0, math.sin(th / 2), 0.0],
                "half_extents": [L / 2, r, r]})
        d["collision"]["filtered_pairs"].append([f"{f}_proximal", f"{f}_distal"])
    d.setdefault("source", {})
    d["stay_in_touch_cover"] = {"from": str(SRC.relative_to(ROOT)), "bridge_mm": [L_PROX * 1e3, L_DIST * 1e3], "bridge_face_drop_mm": CROWN * 1e3,
                                "sleeve_mm": SLEEVE * 1e3 if sleeve else 0.0, "original_pads": list(ORIGINAL_PADS)}
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(d, indent=1))
    print(out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
