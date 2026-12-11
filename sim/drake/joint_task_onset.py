"""Stay in Touch E11: is a pad-to-rigid handover born deep? For every rigid-contact event in the training simulator's
scripted tasks (mjwf logs, per-contact depth / force / class), the depth at its first sample, split by whether the
object was on a pad (a pad contact) in the sample before (handover) or not (direct). Drake's stiff reference: the
same for its rigid depth column.

    uv run python joint_task_onset.py [--tag ""]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

ISAAC = Path(__file__).resolve().parent.parent / "isaaclab" / "logs" / "stay_in_touch"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", default="")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    exact = ISAAC / f"mjwf_joint_task{args.tag}.json"
    files = [exact] if exact.exists() else sorted(ISAAC.glob(f"mjwf_joint_task{args.tag}_*.json"))
    rows = [r for f in files for r in json.loads(f.read_text()) if "contacts" in r]
    out = {}
    print("design | handover events: n, onset depth p50 / p90 (mm), pad depth just before p50 | direct events: n, onset p50 / p90")
    for des in ("rev", "rev_knuckle", "cfl", "cfl_cont", "cfl_cover"):
        hand, direct, before = [], [], []
        for r in rows:
            if r["design"] != des:
                continue
            cs = r["contacts"]
            prev_r = 0.0
            for k, c in enumerate(cs):
                rd = max([d for d, f, cl in c if cl == 1] + [0.0])
                if rd > 0 and prev_r <= 0:  # a rigid event starts
                    pad_prev = max([d for d, f, cl in cs[k - 1] if cl != 1] + [0.0]) if k > 0 else 0.0
                    (hand if pad_prev > 0 else direct).append(rd)
                    if pad_prev > 0:
                        before.append(pad_prev)
                prev_r = rd
        rec = {"handover_n": len(hand), "handover_p50": float(np.median(hand)) if hand else None,
               "handover_p90": float(np.percentile(hand, 90)) if hand else None,
               "pad_before_p50": float(np.median(before)) if before else None,
               "direct_n": len(direct), "direct_p50": float(np.median(direct)) if direct else None,
               "direct_p90": float(np.percentile(direct, 90)) if direct else None}
        out[des] = rec
        f = lambda v: "-" if v is None else f"{v:.2f}"  # noqa: E731
        print(f"{des:12s} | {rec['handover_n']:4d}, {f(rec['handover_p50'])} / {f(rec['handover_p90'])}, "
              f"{f(rec['pad_before_p50'])} | {rec['direct_n']:4d}, {f(rec['direct_p50'])} / {f(rec['direct_p90'])}")
    D = Path(f"logs/joint_task_drake{args.tag}.json")
    if D.exists():
        on = []
        for r in json.loads(D.read_text()):
            if "traj" not in r:
                continue
            a = np.array(r["traj"])[:, 8]
            on += [float(a[k]) for k in range(1, len(a)) if a[k] > 0 and a[k - 1] <= 0]
        print(f"Drake stiff reference: {len(on)} rigid events, onset depth p50 {np.median(on):.3f} p90 "
              f"{np.percentile(on, 90):.3f} mm")
        out["drake"] = {"n": len(on), "p50": float(np.median(on)), "p90": float(np.percentile(on, 90))}
    if args.out:
        args.out.write_text(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
