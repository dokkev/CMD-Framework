"""Fig. 4 (learned policies) data: the share of the original hand's performance that each redesign keeps when a policy
trained on O runs on it zero-shot (pad friction 1.3, mean of eval seeds 94000 and 95000), per training seed.

- walk (7b'): a finger walks an object along its pads; walked mm per episode.
- relay (7a'): the fingertip's end turns a dial; rotation per episode, face anchor (the same face-frame coordinates on
  every hand), each hand over O's.
- cube: a whole-hand policy turns a cube about the vertical axis; signed rotation per episode.

Training seeds 20 and 21 come from logs/pr_mr_transfer (walk, relay: both checkpoints in one file; cube seed 20) and
logs/pr_mr_transfer_cube_s21 (cube seed 21); seeds 22-24 from logs/pr_mr_transfer_s<seed>
(docs/experimental/pr_mr.md, "Pre-registration: training seeds 22-24"). A seed counts only if O's own score passes the
validity gate (half of seed 20's: walk 260 mm, relay 140 deg, cube 460 deg); a seed that fails is listed under
"failed_seeds" and left out of "seeds" and the ratios. Every list in "O" and "ratio" is aligned with "seeds"; a hand run
on fewer seeds (MS: 20 and 21 only) lists its own under "hand_seeds".

Hands: O, R (Pad-Pad), U (Coverage), SK (Skeleton, conv_e25), MRM (MO-Pad, CoDe in the paper), MS (Palm-Tip).

    python3 paper-rss/figures/rl_sync.py  ->  report/KiT/study4/data/rl_transfer.json
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
L = ROOT / "sim" / "isaaclab" / "logs"
HANDS = ("R", "U", "SK", "MRM", "MS")
EVAL_SEEDS = (94000, 95000)
TRAIN_SEEDS = (20, 21, 22, 23, 24, 25)  # 25 replaces walk s24, which failed the gate (2026-11-28)
GATE = {"walk": 260.0, "relay": 140.0, "cube": 460.0}
"""The validity gate on O's own score: half of seed 20's (walk 519 mm, relay 280 deg, cube 919 deg)."""
KEY = {"walk": "walked_mm_mean", "relay": "rotation_deg_mean", "cube": "signed_rotation_deg_mean"}


def per_ckpt(path_fmt, key):
    """Mean over the eval seeds of `key`, one value per training checkpoint in the file (list) or one (dict)."""
    vals = []
    for s in EVAL_SEEDS:
        d = json.loads(Path(path_fmt.format(s=s)).read_text())
        d = d if isinstance(d, list) else [d]
        vals.append([x[key] for x in d])
    return np.mean(vals, axis=0).tolist()


def path_fmt(task, hand, seed):
    """The eval file of `hand` under training seed `seed`, and the index of that seed's checkpoint in it."""
    name = {"walk": f"walk/{hand}_mu1.3_seed{{s}}.json", "relay": f"relay/face_{hand}_mu1.3_seed{{s}}.json",
            "cube": f"cube/eval_{hand}_mu1.3_seed{{s}}.json"}[task]
    if seed >= 22:
        return L / f"pr_mr_transfer_s{seed}" / name, 0
    if task == "cube":
        return L / ("pr_mr_transfer" if seed == 20 else "pr_mr_transfer_cube_s21") / name, 0
    return L / "pr_mr_transfer" / name, seed - 20  # walk, relay: seeds 20 and 21 in one file


def score(task, hand, seed):
    p, i = path_fmt(task, hand, seed)
    if not Path(str(p).format(s=EVAL_SEEDS[0])).exists():
        return None
    return per_ckpt(str(p), KEY[task])[i]


def main():
    out = {"note": __doc__.split("\n\n")[0], "gate": GATE, "tasks": {}}
    for task in ("walk", "relay", "cube"):
        seeds, failed, o = [], {}, []
        for sd in TRAIN_SEEDS:
            v = score(task, "O", sd)
            if v is None:
                continue
            if v < GATE[task]:
                failed[sd] = v
                continue
            seeds.append(sd)
            o.append(v)
        ratio, hand_seeds = {}, {}
        for h in HANDS:
            vals = [(sd, score(task, h, sd)) for sd in seeds]
            have = [(sd, v / oo) for (sd, v), oo in zip(vals, o) if v is not None]
            ratio[h] = [r for _, r in have]
            if len(have) < len(seeds):
                hand_seeds[h] = [sd for sd, _ in have]
        out["tasks"][task] = {"seeds": seeds, "failed_seeds": failed, "O": o, "ratio": ratio, "hand_seeds": hand_seeds}
    dest = ROOT / "report" / "KiT" / "study4" / "data" / "rl_transfer.json"
    dest.write_text(json.dumps(out, indent=1))
    for name, t in out["tasks"].items():
        print(name, "seeds", t["seeds"], "failed", t["failed_seeds"])
        for h, r in t["ratio"].items():
            print(f"  {h:4s}", [round(v, 3) for v in r], "mean", round(float(np.mean(r)), 3) if r else None)


if __name__ == "__main__":
    main()
