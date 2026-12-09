"""Stay in Touch: how far each contact model sits from the FEM pad in the joint press, discrete vs continuous pads.

Inputs: logs/joint_press.json (Drake point, hydro, fem), ../isaaclab/logs/stay_in_touch/mjw_joint_press.json
(MuJoCo-Warp, convex pieces), newton_joint_press_{mesh,hydro}.json (Newton's pipeline, one mesh per pad body).

Per condition (variant, q, object, placement, force) and simulator, against the FEM pad of a material:
- d_angle: |force direction - FEM's| (deg);
- d_sink: |sink - FEM's| (mm);
- mismatch: the outcome differs from FEM's (contact with the housing yes/no, or lost yes/no), or d_angle > 10 deg.
Each design is compared with the FEM pad of the same design and material.

    uv run python joint_press_analyze.py [--out ../../report/stay_in_touch/data/joint_press_gap.json]
"""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"


def load():
    rows = json.loads(Path("logs/joint_press.json").read_text())
    for name in ("mjw_joint_press.json", "newton_joint_press_mesh.json", "newton_joint_press_hydro.json"):
        p = ISAAC / name
        if p.exists():
            rows += json.loads(p.read_text())
    return [r for r in rows if "error" not in r and "sink_mm" in r and r.get("mode") != "traverse"]


def housing(r):
    return bool(r.get("housing_N", 0.0) > 0.05 or r.get("housing_overlap_mm", 0.0) > 0.0)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    rows = load()
    fem = {(r["variant"], r["q"], r["obj"], r["placement"], r["force"], r.get("mat")): r
           for r in rows if r["model"] == "fem"}
    mats = sorted({k[-1] for k in fem})
    sims = sorted({r["model"] for r in rows if r["model"] != "fem"})
    out = defaultdict(list)
    for r in rows:
        if r["model"] == "fem":
            continue
        for fv in [r["variant"]]:
            for mat in mats:
                f = fem.get((fv, r["q"], r["obj"], r["placement"], r["force"], mat))
                if f is None:
                    continue
                da = abs(r["angle_deg"] - f["angle_deg"])
                ds = abs(r["sink_mm"] - f["sink_mm"])
                mis = (housing(r) != housing(f)) or (r["lost"] != f["lost"]) or da > 10.0
                out[(r["model"], fv, mat)].append({"q": r["q"], "obj": r["obj"], "placement": r["placement"],
                                                   "force": r["force"], "d_angle": da, "d_sink": ds, "mismatch": mis})
    summary = []
    print(f"{'simulator':14s} {'FEM variant':22s} {'mat':9s} {'n':>4s} | {'d_angle p50/p90':>16s} | "
          f"{'d_sink p50/p90 mm':>18s} | mismatch")
    for (sim, fv, mat), lst in sorted(out.items()):
        a = np.array([x["d_angle"] for x in lst])
        s = np.array([x["d_sink"] for x in lst])
        mm = np.mean([x["mismatch"] for x in lst])
        summary.append({"sim": sim, "fem_variant": fv, "mat": mat, "n": len(lst),
                        "d_angle_p50": float(np.median(a)), "d_angle_p90": float(np.percentile(a, 90)),
                        "d_sink_p50": float(np.median(s)), "d_sink_p90": float(np.percentile(s, 90)),
                        "mismatch": float(mm)})
        print(f"{sim:14s} {fv:22s} {mat:9s} {len(lst):4d} | {np.median(a):6.1f} / {np.percentile(a, 90):6.1f} | "
              f"{np.median(s):7.2f} / {np.percentile(s, 90):7.2f} | {100 * mm:5.1f}%")
    # condition slices: discrete minus continuous (supported) mismatch, per factor
    print("\nmismatch by factor (rev | cfl | cfl_cont), all simulators pooled:")
    for factor in ("q", "obj", "placement", "force"):
        for mat in mats:
            vals = defaultdict(lambda: defaultdict(list))
            for (sim, fv, m), lst in out.items():
                if m != mat:
                    continue
                for x in lst:
                    vals[x[factor]][fv].append(x["mismatch"])
            for lev in sorted(vals, key=str):
                d = vals[lev]
                cells = " | ".join(f"{100 * np.mean(d[v]):5.1f}%" if d[v] else "   - " for v in
                                   ("rev", "cfl", "cfl_cont"))
                print(f"  {mat:9s} {factor:9s} {str(lev):10s} {cells}")
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"summary": summary, "rows": {"|".join(map(str, k)): v for k, v in out.items()}},
                                       indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
