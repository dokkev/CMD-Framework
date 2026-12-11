# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: object-level audit by region of the hand (audit_check.py outputs), for the CoDe v1 hand set.

One deterministic episode per environment and one object per episode. An unrealistic contact is the object overlapping
a rigid shape by more than ``--thr`` (off-pad) or a pad by more than its thickness (through-pad). Events are runs of
contiguous steps. Rigid shapes are grouped by where they are:

- ``mcp``: the MCP bodies (bone capsule and the MCP flexion servo housing), at the proximal pad's start;
- ``pip``: the phalanges' own rigid shapes (bones, the PIP servo housing or knuckle), at and around the PIP joint;
- ``palm``: the palm housing;
- ``thumb``: the thumb's rigid shapes.

The linkage (``*_servo_link``, ``*_driver_link``) does not collide in the CoDe v1 hands and is left out.

    uv run python scripts/stay_in_touch/audit_regions.py logs/stay_in_touch/walk_V1/audit_walk_V1_s20_check.npz ...
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

REGIONS = ("mcp", "pip", "palm", "thumb")


def region(label: str) -> str | None:
    body = label.split("/")[-2] if "/" in label else label
    if label.endswith("_pad"):
        return "pad"
    if body.endswith(("_servo_link", "_driver_link")):
        return None
    if body.startswith("thumb"):
        return "thumb"
    if body == "palm":
        return "palm"
    if body.endswith("_mcp"):
        return "mcp"
    return "pip"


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


def summarise(path: Path, thr: float, pad_thick: float) -> dict:
    z = np.load(path, allow_pickle=True)
    depth, alive = z["depth"], z["alive"].astype(bool)
    labels = [str(s) for s in z["labels"]]
    reg = [region(lab) for lab in labels]
    n = depth.shape[1]

    def worst(name):
        idx = [k for k, r in enumerate(reg) if r == name]
        return depth[:, :, idx].max(2) if idx else np.zeros(depth.shape[:2])

    series = {r: worst(r) for r in REGIONS}
    series["through_pad"] = np.maximum(worst("pad") - pad_thick, 0.0)
    series["off_pad"] = np.maximum.reduce([series[r] for r in REGIONS])
    series["any"] = np.maximum(series["off_pad"], series["through_pad"])
    out = {"file": str(path), "episodes": n, "steps": int(alive.sum()), "threshold_mm": thr, "pad_thickness_mm": pad_thick}
    for name, s in series.items():
        ev = [events(np.where(alive[:, e], s[:, e], 0.0), thr) for e in range(n)]
        dep = [d for e in ev for d in e]
        out[name] = {"episodes": float(np.mean([bool(e) for e in ev])), "events_per_episode": float(np.mean([len(e) for e in ev])),
                     "depth_p50_mm": float(np.median(dep)) if dep else 0.0,
                     "depth_p90_mm": float(np.percentile(dep, 90)) if dep else 0.0,
                     "step_share": float(((s > thr) & alive).sum() / max(alive.sum(), 1))}
    if "walked" in z.files:
        w = z["walked"]
        out["walked_mm"] = float(np.mean(w.max(0)) * (1e3 if np.nanmax(np.abs(w)) < 5 else 1.0))
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("checks", type=Path, nargs="+")
    ap.add_argument("--thr", type=float, default=0.2, help="mm")
    ap.add_argument("--pad_thick", type=float, default=4.0, help="mm (CoDe v1's pads)")
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()
    res = [summarise(p, args.thr, args.pad_thick) for p in args.checks]
    cols = ("any", "off_pad", "mcp", "pip", "palm", "thumb", "through_pad")
    for r in res:
        print(f"{Path(r['file']).name}: {r['episodes']} episodes, {r['steps']} steps" + (f", walked {r['walked_mm']:.0f} mm" if "walked_mm" in r else ""))
        print("   " + f"{'':12s}" + "".join(f"{c:>13s}" for c in cols))
        for key, fmt in (("episodes", "{:12.0%}"), ("events_per_episode", "{:12.1f}"), ("depth_p50_mm", "{:12.2f}"), ("depth_p90_mm", "{:12.2f}"), ("step_share", "{:12.1%}")):
            print("   " + f"{key:12s}"[:22].ljust(20) + " ".join(fmt.format(r[c][key]) for c in cols))
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"results": res}, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
