"""Stay in Touch: how often the object's contact is unrealistic in the training simulator (MJWarp) during the scripted
joint tasks, counting pads too: a contact is unrealistic when

- it is with a rigid part and deeper than THR (a real rigid part stops the object), or
- it is with a pad, bridge or sleeve and deeper than the real elastomer would compress at that contact's normal force,
  by more than THR. The real compression is the FEM pad's on its face (joint_press.json, fem, face-6/face-2, 4 mm
  pad, the medians at 1 and 5 N fitted as a F^b per material and object; the bar uses the cylinder's), scaled by the
  layer's thickness / 4 mm (a thin bonded layer: compression ~ thickness) and capped at 75 % of the thickness
  (bottoming out). The FEM numbers include Drake's fixed contact layer (0.18 mm at 1 N), so the allowance is generous.

Per run (one object): whether any unrealistic contact occurred, the number of events (contiguous samples), and the
deepest excess per event; per material (silicone, TPU). The problem case is split out: the object touching a rigid
part OFF the pad (a rigid contact while no pad contact is compressed past its allowance: it left the pad's cover),
against THROUGH the pad (a rigid contact while a pad is compressed past its allowance). The Drake reference counts the
runs whose object touches a rigid part at all (force > 0.05 N): how often the real object would meet rigid structure.

    uv run python joint_task_realism.py [--tag "" | _t2 | _grasp] [--out ...]
"""
from __future__ import annotations

import argparse
import json
import os
from collections import defaultdict
from pathlib import Path

import numpy as np

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"
THR = 0.1
MATS = ("silicone", "tpu")
T_BRIDGE, T_SLEEVE = 2.5, 2.0


def fem_curves():
    R = [r for r in json.loads(Path("logs/joint_press.json").read_text()) if r["model"] == "fem"
         and r.get("mode") != "traverse" and r["placement"] in ("face-6", "face-2") and r["variant"] in ("rev", "cfl")]
    med = defaultdict(list)
    for r in R:
        med[(r["mat"], r["obj"], r["force"])].append(r["sink_mm"])
    out = {}
    for mat in MATS:
        for obj in ("sphere", "cylinder", "cube_edge"):
            s1, s5 = np.median(med[(mat, obj, 1.0)]), np.median(med[(mat, obj, 5.0)])
            b = float(np.log(s5 / s1) / np.log(5.0))
            out[(mat, obj)] = (float(s1), b)
        out[(mat, "bar")] = out[(mat, "cylinder")]
    return out


def allowance(curves, mat, obj, f, thick, pad_t):
    a, b = curves[(mat, obj)]
    return min(a * max(f, 1e-6) ** b * thick / 4.0, 0.75 * thick) if f > 0 else 0.0


def run_excess(r, curves, mat, pad_t):
    """Per sample: the largest unrealistic excess (mm) over the object's contacts."""
    out = []
    for cs in r["contacts"]:
        e = 0.0
        for depth, f, cls in cs:
            if cls == 1:
                e = max(e, depth)
            else:
                t = pad_t if cls == 0 else (T_SLEEVE if r["design"] in ("cfl_cover", "cfl_slide_cover") else T_BRIDGE)
                e = max(e, depth - allowance(curves, mat, r["obj"], f, t, pad_t))
        out.append(e)
    return np.array(out)


def _touch_events(x):
    ev, on = [], False
    for v in x:
        if v > 0 and not on:
            ev.append(1)
        on = v > 0
    return ev


def events(x):
    ev, cur = [], 0.0
    for v in x:
        if v > THR:
            cur = max(cur, v)
        elif cur > 0:
            ev.append(cur)
            cur = 0.0
    if cur > 0:
        ev.append(cur)
    return ev


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="")
    ap.add_argument("--drake_tag", default=None, help="the Drake reference's tag (default: --tag)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    pad_t = float(os.environ.get("JOINT_PAD_T_MM", "2.0" if args.tag == "_t2" else "4.0"))
    exact = ISAAC / f"mjwf_joint_task{args.tag}.json"
    files = [exact] if exact.exists() else sorted(ISAAC.glob(f"mjwf_joint_task{args.tag}_*.json"))
    rows = [r for f in files for r in json.loads(f.read_text()) if "contacts" in r]
    curves = fem_curves()
    dfile = Path(f"logs/joint_task_drake{args.tag if args.drake_tag is None else args.drake_tag}.json")
    drake_rigid = {}
    if dfile.exists():
        D = [r for r in json.loads(dfile.read_text()) if "traj" in r]
        for des in {r["design"] for r in D}:
            drake_rigid[des] = float(np.mean([np.array(r["traj"])[:, 6].max() > 0.05 for r in D if r["design"] == des]))
    print("FEM face compression a F^b (mm, N):", {f"{m}/{o}": (round(a, 3), round(b, 2)) for (m, o), (a, b) in curves.items()})
    summary = {}
    for mat in MATS:
        print(f"\n== allowance from the {mat} pad; pads {pad_t:g} mm | runs with an unrealistic contact | "
              f"events per run | excess p50 / p90 (mm) | of which rigid-part events | by object")
        for des in ("rev", "rev_knuckle", "cfl", "cfl_cont", "cfl_cover", "cfl_slide", "cfl_slide_cover"):
            R = [r for r in rows if r["design"] == des]
            if not R:
                continue
            per = []
            for r in R:
                ex = run_excess(r, curves, mat, pad_t)
                off, thr_ = [], []
                for cs in r["contacts"]:
                    rd = max([d for d, f, c in cs if c == 1] + [0.0])
                    over = any(c != 1 and d - allowance(curves, mat, r["obj"], f, pad_t if c == 0 else
                               (T_SLEEVE if r["design"] in ("cfl_cover", "cfl_slide_cover") else T_BRIDGE), pad_t) > THR for d, f, c in cs)
                    off.append(rd if (rd > 0 and not over) else 0.0)
                    thr_.append(rd if (rd > 0 and over) else 0.0)
                per.append({"obj": r["obj"], "ev": events(ex), "rig_ev": events(np.array(off) + np.array(thr_)),
                            "off": bool(any(v > 0 for v in off)), "through": bool(any(v > 0 for v in thr_)),
                            "off_ev": len(_touch_events(off)), "through_ev": len(_touch_events(thr_))})
            dep = [d for p in per for d in p["ev"]]
            byo = defaultdict(list)
            for p in per:
                byo[p["obj"]].append(bool(p["ev"]))
            s = {"runs": len(per), "share": float(np.mean([bool(p["ev"]) for p in per])),
                 "off_pad_runs": float(np.mean([p["off"] for p in per])),
                 "through_pad_runs": float(np.mean([p["through"] for p in per])),
                 "off_pad_events": float(np.mean([p["off_ev"] for p in per])),
                 "events": float(np.mean([len(p["ev"]) for p in per])),
                 "rigid_events": float(np.mean([len(p["rig_ev"]) for p in per])),
                 "p50": float(np.median(dep)) if dep else 0.0, "p90": float(np.percentile(dep, 90)) if dep else 0.0,
                 "by_object": {o: float(np.mean(v)) for o, v in byo.items()}}
            summary[f"{mat}|{des}"] = s
            dr = drake_rigid.get(des)
            print(f"  {des:12s} {100 * s['share']:5.1f}% | {s['events']:5.2f} | {s['p50']:4.2f} / {s['p90']:4.2f} | "
                  f"OFF-PAD rigid: {100 * s['off_pad_runs']:4.0f}% runs ({s['off_pad_events']:.2f}/run) | through-pad: "
                  f"{100 * s['through_pad_runs']:4.0f}% | Drake rigid touch {'-' if dr is None else f'{100 * dr:.0f}%'} | "
                  + " ".join(f"{o} {100 * v:3.0f}%" for o, v in s["by_object"].items()))
            s["drake_rigid_touch_runs"] = dr
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"threshold_mm": THR, "pad_mm": pad_t, "fem_curves":
                                        {f"{m}|{o}": v for (m, o), v in curves.items()}, "summary": summary}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
