#!/usr/bin/env python3
"""Research joint design -> Study 3's Drake tasks: one front design's O, CoDe and Skeleton hands as CoDe hand parameter
files, and the two-pad placements where the research O grasps (Study 3's e17 rule, with this O).

    python scripts/research/hardware/study3_hands.py [--front ma_convergence] [--seed 2] [--pick code]

Hands (``output/sim/study3/hands/cfl_q120_<id>.yaml``, Study 3's mapping ``make_hands.hand_parameters``, checked
against the design's own tip and contact paths): ``h3to3_reso`` (O), ``h3to<h>_rescode``, ``h3to<h>_resskel``.
Placements (``output/research/hardware/study3/grasps.json``): a cylinder (rho 15, 20 mm) where O's two pads touch it
at q0 (every 5 deg from 20 to 120), kept when every hand's pads touch it too (e17's rule), x_c on O's proximal face.
The Drake tasks read O from ``STUDY3_O=h3to3_reso`` (``sim/drake/two_pad_drake.py``'s ``hand_file``).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for p in (ROOT, HERE, ROOT / "scripts" / "study", ROOT / "scripts" / "study" / "study3_trajectory",
          ROOT / "scripts" / "study" / "exploratory"):
    sys.path.insert(0, str(p))
import joint  # noqa: E402
import make_hands as M  # noqa: E402
import e16_cylinder_regrasp as e16  # noqa: E402
from core.morphology.code_hand.parameters import PROTOTYPE  # noqa: E402
from core.optimization.analysis.contact_kinematics import paths  # noqa: E402

OUT = ROOT / "output" / "research" / "hardware" / "study3"
NAMES = {"o": "h3to3_reso", **{f"code_{h}": f"h3to{h}_rescode" for h in (5, 7, 9)},
         **{f"skeleton_{h}": f"h3to{h}_resskel" for h in (5, 7, 9)}}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--front", default="ma_convergence")
    ap.add_argument("--seed", default="2")
    ap.add_argument("--pick", choices=("code", "skeleton"), default="code")
    args = ap.parse_args(argv)
    settings = yaml.safe_load((HERE / "joint.yaml").read_text())
    base, cfg = joint.joint_config(settings, settings["thickness_mm"])
    front = ROOT / settings["output"] / args.front / "front.csv"
    row = min((r for r in csv.DictReader(front.open()) if r["seed"] == args.seed),
              key=lambda r: float(r[f"{args.pick}_score"]))
    q_req = math.radians(float(cfg.of("o").required_rom_deg if hasattr(cfg.of("o"), "required_rom_deg") else 120.0))
    hands, ok = {}, True
    for h, name in NAMES.items():
        x = tuple(float(v) for v in row[f"x_{h}"].split(";"))
        c = cfg.of(h)
        t = 3.0 if h == "o" else float(h.split("_")[1])
        finger, pads = M.hand_parameters(x, c, t)
        tip_err, contact_err = M.check(base, x, c, finger, pads, q_req)
        change = None if h == "o" else float(row[f"change_{h}_mm"])
        print(f"{name}: tip {tip_err:.1e}, contact {contact_err:.1e} mm; change {change}")
        if max(tip_err, contact_err) > 1e-6:
            ok = False
            continue
        doc = {"base": str(Path("../../../../core/morphology/code_hand") / PROTOTYPE.name), "finger": finger, "pads": pads,
               "source": {"study": f"research joint design ({front.relative_to(ROOT)}, seed {args.seed}, best {args.pick})",
                          "label": h, "design": [round(v, 6) for v in x], "required_flexion_deg": 120.0,
                          "pad_thickness_mm": t, "change_mm": change, "ma_wc": float(row[f"ma_{h}"]),
                          "c_pad_mean": float(row[f"c_pad_{h}"])}}
        (M.OUT / f"cfl_q120_{name}.yaml").write_text(yaml.safe_dump(doc, sort_keys=False))
        hands[h] = (x, c)
    if not ok:
        return 1
    # placements: O's grasps that every hand's pads also reach (e17)
    x0, c0 = hands["o"]
    ref = paths(base, x0, c0, samples=e16.SAMPLES)
    q, contact0 = np.asarray(ref["q"]), np.asarray(ref["contact"])
    pad0 = e16.pads(base, x0, c0)
    curves = {h: (np.asarray(paths(base, x, c, samples=e16.SAMPLES)["contact"]), e16.pads(base, x, c))
              for h, (x, c) in hands.items() if h != "o"}
    out = []
    for rho in (15.0, 20.0):
        for q0 in np.arange(20.0, 120.0 + 0.1, 5.0):
            entry = {"rho_mm": rho, "q0_deg": float(q0), "O": float(q0), "x_c_mm": None}
            for h, (cx, (prox, l2)) in curves.items():
                got = e16.regrasp(q, contact0, cx, math.radians(q0), rho)
                if got is None:
                    entry = None
                    break
                dq, ds, x_c, s0, s_x = got
                if not (max(prox[0], pad0[0][0]) <= x_c <= min(prox[1], pad0[0][1]) and -pad0[1] <= s0 <= 0
                        and -l2 <= s_x <= 0):
                    entry = None
                    break
                entry[NAMES[h]] = float(q0 + dq)
                entry["x_c_mm"] = float(x_c)
                entry[f"ds_{NAMES[h]}"] = ds
            if entry is not None:
                out.append(entry)
    OUT.mkdir(parents=True, exist_ok=True)
    # every hand's changes from O, all three: the contact path in F_p (prox) and F_1 (base), the fingertip's (skel)
    depth = {h: float(base.report(base.evaluate(x, c))["proximal_depth_mm"]) for h, (x, c) in hands.items()}
    p0 = paths(base, x0, c0)
    changes = {}
    for h, (x, c) in hands.items():
        p = paths(base, x, c)
        d = np.asarray(p["contact"]) - np.asarray(p0["contact"])
        prox = float(np.max(np.linalg.norm(d, axis=1)))
        bse = float(np.max(np.linalg.norm(d - np.array([0.0, depth[h] - depth["o"]]), axis=1)))
        skel = float(np.max(np.linalg.norm(np.asarray(p["tip"]) - np.asarray(p0["tip"]), axis=1)))
        changes[NAMES[h]] = {"prox_mm": prox, "base_mm": bse, "contact_mm": max(prox, bse), "skel_mm": skel,
                             "ma_wc": float(row[f"ma_{h}"]), "c_pad_mean": float(row[f"c_pad_{h}"])}
        print(f"  {NAMES[h]:15s} prox {prox:.2f} base {bse:.2f} skel {skel:.2f} mm")
    (OUT / "hands.json").write_text(json.dumps(changes, indent=1))
    (OUT / "grasps.json").write_text(json.dumps({"flexion_deg": 120.0, "front": str(front.relative_to(ROOT)),
                                                 "seed": args.seed, "pick": args.pick, "hands": NAMES,
                                                 "grasps": out}, indent=1))
    print(f"{len(out)} placements -> {(OUT / 'grasps.json').relative_to(ROOT)}: "
          + ", ".join(f"rho {r:g}: q0 {[int(e['q0_deg']) for e in out if e['rho_mm'] == r]}" for r in (15.0, 20.0)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
