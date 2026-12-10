# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: object-level comparison of penetration audits (audit_check.py outputs) of finger-walk policies, e.g.
hand O vs hand OC (O with the continuous joint cover). One deterministic episode per environment, one cylinder per
episode: per episode, whether the cylinder overlapped a rigid shape (every non-pad shape) by more than the threshold,
or a pad by more than its thickness; the number of such events (contiguous steps) and their depths; and the same for
the four-bar bars (driver and servo links) alone.

    uv run python scripts/stay_in_touch/audit_compare.py logs/stay_in_touch/audit_walk_O_s20_raw_check.npz \\
        logs/stay_in_touch/walk_cover/audit_walk_OC_s20_raw_check.npz
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

PAD_THICK_MM = 3.0


def events(x, thr):
    out, cur = [], 0.0
    for v in x:
        if v > thr:
            cur = max(cur, v)
        elif cur > 0:
            out.append(cur)
            cur = 0.0
    if cur > 0:
        out.append(cur)
    return out


def summarise(path, thr):
    z = np.load(path, allow_pickle=True)
    depth, alive = z["depth"], z["alive"].astype(bool)  # (steps, envs, shapes) mm, (steps, envs)
    labels = [str(s) for s in z["labels"]]
    is_pad = np.array([lab.endswith("_pad") for lab in labels])
    is_bar = np.array([("driver_link" in lab or "servo_link" in lab) and not lab.endswith("_pad") for lab in labels])
    rig = np.where(~is_pad[None, None], depth, 0).max(2)
    through = np.where(is_pad[None, None], depth, 0).max(2) > PAD_THICK_MM
    bad = np.maximum(rig, np.where(through, np.where(is_pad[None, None], depth, 0).max(2) - PAD_THICK_MM, 0))
    bar = np.where(is_bar[None, None], depth, 0).max(2)
    n = depth.shape[1]
    per_env = []
    for e in range(n):
        a = alive[:, e]
        ev = events(np.where(a, bad[:, e], 0), thr)
        evb = events(np.where(a, bar[:, e], 0), thr)
        per_env.append({"any": bool(ev), "events": len(ev), "depths": ev, "bar_any": bool(evb), "bar_events": len(evb),
                        "steps": int(a.sum())})
    dep = [d for p in per_env for d in p["depths"]]
    by_shape = {}
    for k, lab in enumerate(labels):
        if is_pad[k]:
            continue
        m = (depth[:, :, k] > thr) & alive
        if m.any():
            by_shape[lab.split("/")[-2] if "/" in lab else lab] = int(m.any(0).sum())
    return {"file": str(path), "episodes": n, "episodes_with_unrealistic_contact": float(np.mean([p["any"] for p in per_env])),
            "events_per_episode": float(np.mean([p["events"] for p in per_env])),
            "event_depth_p50": float(np.median(dep)) if dep else 0.0,
            "event_depth_p90": float(np.percentile(dep, 90)) if dep else 0.0,
            "episodes_with_bar_contact": float(np.mean([p["bar_any"] for p in per_env])),
            "bar_events_per_episode": float(np.mean([p["bar_events"] for p in per_env])),
            "episodes_per_rigid_shape": by_shape}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("checks", type=Path, nargs="+")
    ap.add_argument("--thr", type=float, default=0.2, help="mm (the spec's eps_rigid)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    res = [summarise(p, args.thr) for p in args.checks]
    for r in res:
        print(f"{Path(r['file']).name}: {r['episodes']} episodes | unrealistic contact in "
              f"{100 * r['episodes_with_unrealistic_contact']:.0f}% | {r['events_per_episode']:.1f} events/episode | "
              f"depth p50 {r['event_depth_p50']:.2f} p90 {r['event_depth_p90']:.2f} mm | bars: "
              f"{100 * r['episodes_with_bar_contact']:.0f}% of episodes, {r['bar_events_per_episode']:.1f} events")
        print("   episodes touching each rigid shape:", r["episodes_per_rigid_shape"])
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"threshold_mm": args.thr, "results": res}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
