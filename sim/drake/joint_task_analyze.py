"""Stay in Touch: unrealistic contact during the scripted joint task (joint_task.py, Drake stiff reference;
mjw_joint_task.py, MJWarp with the training contact). The geometric checker (joint_kin.contact_depths) on each
simulator's own logged body poses and object position, every sample:

- rigid: the deepest overlap of the object with a rigid part (links, pin housings, bar); split by part group: 'link'
  (the phalanges under the pads) and 'joint' (housings, bar);
- per run: the deepest rigid overlap, the share of samples with rigid overlap > 0.1 mm, the object's peak speed and
  the path deviation from the Drake run of the same condition (max |(x, z) - Drake's| over time).

    uv run python joint_task_analyze.py [--out ../../report/stay_in_touch/data/joint_task.json]
"""
from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

import joint_kin as K

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"
OFF = 9  # first body-pose column in both logs


def evaluate(r):
    a = np.array(r["traj"])
    names = r["bodies"]
    rig, link, joint, pad = [], [], [], []
    for row in a:
        bp = {"world": (0.0, 0.0, 0.0)}
        bp.update({n: tuple(row[OFF + 3 * i:OFF + 3 * i + 3]) for i, n in enumerate(names)})
        o, each = K.contact_depths(r["design"], row[1], r["obj"], row[3:5], bp, per_part=True)
        rig.append(o["rigid"])
        pad.append(o["pad"])
        link.append(max(v for n, v in each.items() if n.startswith("link")))
        joint.append(max([v for n, v in each.items() if n.startswith(("housing", "bar"))] + [0.0]))
    return a, np.array(rig), np.array(link), np.array(joint), np.array(pad)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    runs = {"drake": json.loads(Path("logs/joint_task_drake.json").read_text()),
            "mjwarp": json.loads((ISAAC / "mjw_joint_task.json").read_text())}
    ev = {}
    for sim, rows in runs.items():
        for r in rows:
            key = (r["design"], r["obj"], r["scenario"], r["force"])
            if "traj" not in r:
                ev[(sim, *key)] = {"error": r.get("error")}
                continue
            a, rig, link, joint, pad = evaluate(r)
            ev[(sim, *key)] = {"a": a, "rigid": rig, "link": link, "joint": joint, "pad": pad}
    out = {}
    for (sim, *key), e in ev.items():
        if "error" in e:
            out["|".join(map(str, (sim, *key)))] = {"error": e["error"]}
            continue
        a = e["a"]
        rec = {"rigid_max": float(e["rigid"].max()), "link_max": float(e["link"].max()),
               "joint_max": float(e["joint"].max()), "rigid_share": float(np.mean(e["rigid"] > 0.1)),
               "pad_max": float(e["pad"].max()), "vmax": float(a[:, 7].max()), "fx_max_over_F": float(np.abs(a[:, 5]).max() / key[3]),
               "escaped": bool(a[:, 4].min() < -20.0)}
        d = ev.get(("drake", *key))
        if sim != "drake" and d and "a" in d:
            da = d["a"]
            xi = np.interp(da[:, 0], a[:, 0], a[:, 3])
            zi = np.interp(da[:, 0], a[:, 0], a[:, 4])
            rec["path_dev_max"] = float(np.max(np.hypot(xi - da[:, 3], zi - da[:, 4])))
        out["|".join(map(str, (sim, *key)))] = rec
    # summary per simulator and design
    print(f"{'sim':7s} {'design':12s} {'n':>3s} | rigid max p50/p90/max | joint-part max p90 | share>0.1mm | vmax p90 | "
          f"path dev vs Drake p50/p90 | escaped")
    summ = {}
    for sim in ("drake", "mjwarp"):
        for des in ("rev", "rev_knuckle", "cfl", "cfl_cont"):
            R = [v for k, v in out.items() if k.startswith(f"{sim}|{des}|") and "error" not in v]
            errs = sum(1 for k, v in out.items() if k.startswith(f"{sim}|{des}|") and "error" in v)
            if not R:
                continue
            rm = np.array([v["rigid_max"] for v in R])
            jm = np.array([v["joint_max"] for v in R])
            sh = np.array([v["rigid_share"] for v in R])
            vm = np.array([v["vmax"] for v in R])
            pdv = np.array([v["path_dev_max"] for v in R if "path_dev_max" in v])
            esc = sum(v["escaped"] for v in R)
            summ[f"{sim}|{des}"] = {"n": len(R), "errors": errs, "rigid_p50": float(np.median(rm)),
                                    "rigid_p90": float(np.percentile(rm, 90)), "rigid_max": float(rm.max()),
                                    "joint_p90": float(np.percentile(jm, 90)), "share_mean": float(sh.mean()),
                                    "vmax_p90": float(np.percentile(vm, 90)), "escaped": int(esc),
                                    "path_p50": float(np.median(pdv)) if len(pdv) else None,
                                    "path_p90": float(np.percentile(pdv, 90)) if len(pdv) else None}
            s = summ[f"{sim}|{des}"]
            pd = f"{s['path_p50']:5.2f} / {s['path_p90']:6.2f}" if s["path_p50"] is not None else "      -       "
            print(f"{sim:7s} {des:12s} {len(R):3d} | {s['rigid_p50']:5.2f} / {s['rigid_p90']:5.2f} / {s['rigid_max']:5.2f} | "
                  f"{s['joint_p90']:5.2f} | {100 * s['share_mean']:5.1f}% | {s['vmax_p90']:5.3f} | {pd} | {esc}"
                  + (f" | errors {errs}" if errs else ""))
    # by scenario, MJWarp rigid max p90
    print("\nMJWarp rigid max (p90) by scenario:")
    for sc in K.SCENARIOS:
        cells = []
        for des in ("rev", "rev_knuckle", "cfl", "cfl_cont"):
            v = [x["rigid_max"] for k, x in out.items() if k.startswith(f"mjwarp|{des}|") and f"|{sc}|" in k
                 and "error" not in x]
            cells.append(f"{des} {np.percentile(v, 90):5.2f}" if v else f"{des} -")
        print(f"  {sc:16s} " + " | ".join(cells))
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"summary": summ, "runs": out}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
