#!/usr/bin/env python3
"""Stay in Touch: the SiT hand, the current prototype (pivot 8 mm, pad extension 0: config/convergence run_004, the
balanced = most_coverage seed of report/prototype/prototype.md §3b), as CoDe hand parameters and a simulator
description (sim/ builds its assets from the JSON).

    conda run -n cmd python scripts/stay_in_touch/make_sit_hand.py

Uses the prototype track's seed-to-hand mapping (scripts/optimize/prototype/bilevel/make_hand.py: hand_dict) without
changing it, checks the hand model's fingertip against the finger's own sweep over [0, q_req] with the prototype
config, and exports with scripts/export/code_hand_sim.py.
"""
from __future__ import annotations

import csv
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts" / "optimize" / "prototype" / "bilevel"))
from make_hand import PROTOTYPE, VECTOR, hand_dict  # noqa: E402

from core.morphology.code_hand import load  # noqa: E402
from core.morphology.code_hand.model import four_bar  # noqa: E402
from core.optimization.analysis.contact_kinematics import paths  # noqa: E402
from core.optimization.linkage.mechanism import resolve_preset  # noqa: E402
from core.optimization.mechanism import mechanism, read_config_file  # noqa: E402

SEEDS = ROOT / "output" / "linkage" / "config" / "convergence" / "portfolio_001" / "seeds.csv"
CONFIG = ROOT / "scripts" / "optimize" / "prototype" / "config.yaml"
OUT = ROOT / "output" / "stay_in_touch" / "hand"
ROLE = "balanced"


def main() -> int:
    rows = list(csv.DictReader(SEEDS.open()))
    row = next(r for r in rows if ROLE in r["seed_role"].split(";"))
    x = np.array([float(row[k]) for k in VECTOR])
    OUT.mkdir(parents=True, exist_ok=True)
    yml = OUT / "sit_hand_p8e0.yaml"
    doc = {"base": os.path.relpath(PROTOTYPE, OUT), **hand_dict(x),
           "source": {"track": "Stay in Touch hand = prototype (pivot 8 mm, e = 0)", "seeds": str(SEEDS.relative_to(ROOT)),
                      "role": row["seed_role"], "run": row["run"], "candidate": row["candidate"],
                      "c_pad_mean": float(row["c_pad_mean"]), "ma_wc": float(row["ma_wc"]),
                      "finger_length_mm": float(row["finger_length_mm"]), "design": [float(v) for v in x]}}
    yml.write_text("# The SiT hand: written by scripts/stay_in_touch/make_sit_hand.py\n" + yaml.safe_dump(doc, sort_keys=False))
    values = read_config_file(CONFIG)
    base = mechanism(values.pop("mechanism"))
    resolve_preset(values)
    values.pop("output", None)
    values, _ = base.split_settings(values)
    config = base.config_from_mapping(values)
    ref = paths(base, x, config)
    hand, _ = load(yml)
    tips = np.array([four_bar(hand.finger, math.degrees(v)).c for v in np.asarray(ref["q"])])
    worst = float(np.max(np.linalg.norm(tips - np.asarray(ref["tip"]), axis=1)))
    print(yml, "run", row["run"], "C_pad", round(float(row["c_pad_mean"]), 3), "MA", round(float(row["ma_wc"]), 3),
          "L_f", round(float(row["finger_length_mm"]), 1), f"fingertip check max {worst:.2e} mm")
    if worst > 1e-6:
        yml.unlink()
        raise SystemExit(f"fingertip mismatch {worst:.3g} mm")
    js = OUT / "sit_hand_p8e0.json"
    subprocess.run([sys.executable, str(ROOT / "scripts" / "export" / "code_hand_sim.py"), "--params", str(yml),
                    "--out", str(js)], check=True, cwd=ROOT)
    print(js)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
