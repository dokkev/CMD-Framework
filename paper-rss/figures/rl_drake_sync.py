"""Drake sim-to-sim transfer of the Isaac Lab policies (docs/experimental/pr_mr.md), as Fig. 5 reads it: each 7 mm
redesign's mean score over O's, per task, training seed and contact model, from sim/drake/policy_transfer.py's runs
(sim/drake/logs/policy_transfer/<task>_<hand>_s<seed>_<tag>_<contact>.json, tag pt1; logs are not committed).

    python paper-rss/figures/rl_drake_sync.py

Writes report/KiT/study4/data/rl_drake_transfer.json. Training seeds 20-24; a seed counts only where it passed the Isaac Lab
validity gate (the task's "seeds" in rl_transfer.json, written by rl_sync.py, which runs first) and its Drake O run
exists. Every list in "O_score" and "ratio" is aligned with the contact model's "seeds"."""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOGS = ROOT / "sim" / "drake" / "logs" / "policy_transfer"
OUT = ROOT / "report" / "KiT" / "study4" / "data" / "rl_drake_transfer.json"
HANDS = ("MRM", "SK", "U")  # CoDe (MO-Pad), Skeleton, Coverage
SEEDS = (20, 21, 22, 23, 24, 25)
ISAAC = ROOT / "report" / "KiT" / "study4" / "data" / "rl_transfer.json"
TAG = {"walk": "wm1", "relay": "pt1", "cube": "pt1"}
"""Run tags: the walk runs with ``--match mujoco`` (Isaac Lab's domed pads, servo, friction pairs and damping; the
pt1 walk did not run on O), relay and cube as first run."""
TAG_POINT = {"walk": "wm2", "relay": "pt1", "cube": "pt1"}  # file tags <tag>_point
"""Point contact (2026-12-02): the walk's cylinder collides as a 128-sided prism (policy_transfer.py PRISM_SIDES;
Drake's point query gave wrong normals for a Cylinder at a pad's edge), so the wm1 point walk is superseded by wm2.
The relay keeps pt1 (its fingertips press the disk's flat face; a prism disk, pt2_point, cut O's own score). The cube is
a Box and keeps pt1. Hydroelastic runs are unchanged."""


def tag(task, contact):
    return TAG_POINT[task] if contact == "point" else TAG[task]


def main() -> int:
    out = {"source": "sim/drake/policy_transfer.py, tags hydro " + str(TAG) + ", point " + str(TAG_POINT), "tasks": {}}
    valid = {k: v["seeds"] for k, v in json.load(open(ISAAC))["tasks"].items()}
    for task in ("walk", "relay", "cube"):
        t = {}
        for contact in ("point", "hydro"):
            seeds = [s for s in SEEDS if s in valid[task]
                     and (LOGS / f"{task}_O_s{s}_{tag(task, contact)}_{contact}.json").exists()]
            if not seeds:
                continue
            o_score = [json.load(open(LOGS / f"{task}_O_s{s}_{tag(task, contact)}_{contact}.json"))["score_mean"] for s in seeds]
            ratio = {}
            for h in HANDS:
                ps = [LOGS / f"{task}_{h}_s{s}_{tag(task, contact)}_{contact}.json" for s in seeds]
                if all(p.exists() for p in ps):
                    ratio[h] = [json.load(open(p))["score_mean"] / so for p, so in zip(ps, o_score)]
            t[contact] = {"seeds": seeds, "O_score": o_score, "ratio": ratio}
        out["tasks"][task] = t
    OUT.write_text(json.dumps(out, indent=1))
    print(OUT)
    for task, t in out["tasks"].items():
        for c, v in t.items():
            print(task, c, v["seeds"], {h: [round(x, 2) for x in r] + ["mean", round(sum(r) / len(r), 2)]
                                         for h, r in v["ratio"].items()})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
