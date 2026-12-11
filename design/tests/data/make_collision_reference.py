#!/usr/bin/env python3
"""Write ``collision_reference.npz``: designs of every mechanism, evaluated by
the code at the commit that writes it, so a faster collision path can be held
to the same numbers (``tests/test_collision_reference.py``; 2026-12-06).

    python tests/data/make_collision_reference.py

Per config: random designs of its search box, and the designs a short GA run
finds, each also nudged by a few grid steps (near a constraint's edge, where a
touching or barely overlapping pair decides). Stored per design: the design
vector, every constraint, the report's numbers, and for the linkage every
checked pair's gap at each sample of its motion.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from core.optimization.mechanism import mechanism, read_config_file  # noqa: E402
from core.optimization.optimizer import OptimizerSettings  # noqa: E402
from core.optimization.study import MechanismProblem, run_study  # noqa: E402

FLUSH_BEFORE = ("goal.pads.proximal.mount_offset_mm=[0, 10]", "goal.pads.distal.mount_offset_mm=[0, 10]",
                "goal.collision.check.pads_and_own_pins=true")
"""The prototype's pads as when the reference was written (before 2026-12-10: depth searched, kept off the pins)."""
P6 = (*tuple(f"goal.collision.param.pivot_diameter_mm.{k}=6" for k in ("a", "a_prime", "b", "b_prime")), *FLUSH_BEFORE)
RESEARCH_PINS_BEFORE = (*tuple(f"goal.collision.param.pivot_diameter_mm.{k}=6" for k in ("a", "a_prime", "b", "b_prime")),
                        "goal.collision.check.b_prime_pin_and_pip_servo=false",
                        "goal.collision.check.a_b_prime_bar_and_pip_servo=false",
                        "goal.collision.check.a_pin_and_b_pin=false")
"""Research's pivots and linkage-PIP servo checks before 2026-12-11 (6 mm pivots; B's housing, the bar A-B' and
A's against B's unchecked)."""
CONFIGS = {
    # name: (mechanism, config file, overrides)
    "prototype_p6": ("linkage", "scripts/optimize/prototype/config.yaml", P6),
    "prototype": ("linkage", "scripts/optimize/prototype/config.yaml", FLUSH_BEFORE),
    "study_cfl": ("linkage", "scripts/study/cfl.yaml", ()),
    "study_cfl_ideal": ("linkage_idealized", "scripts/study/cfl_ideal.yaml", ()),
    # (research as it was when the reference was written: A's and B's housings off the PIP servo, e in [0, 12],
    # the bars' bows 5 mm either way, no MA floor)
    "research_cfl": ("linkage", "scripts/research/cfl.yaml", ("goal.collision.check.a_pin_and_pip_servo=true",
                                                              "goal.collision.check.b_pin_and_pip_servo=true",
                                                              "goal.pads.extension_mm=[0, 12]",
                                                              "goal.loss.linkage_bar_sagitta_max_mm=5",
                                                              "goal.transmission.ma_min=null",
                                                              "goal.pads.mount_policy=shallowest_supported",
                                                              *FLUSH_BEFORE, *RESEARCH_PINS_BEFORE)),
    "study_2r_dd": ("revolute", "scripts/study/2r_dd.yaml", ()),
    "study_2r_remote": ("revolute_parallel", "scripts/study/2r_remote.yaml", ()),
    "study_rcj": ("rcj", "scripts/study/rcj.yaml", ()),
}
RANDOM, FOUND, NUDGED = 40, 30, 80
SOURCES = {
    # saved fronts (run outputs, not committed): their designs go into the reference, nudged too
    "prototype_p6": "output/linkage/config_ma_ext_front_e*/quick/portfolio_001/seeds.csv",
    "prototype": "output/linkage/config_pivot6_ext0/search/portfolio_001/seeds.csv",
    "study_cfl": "output/study/linkage/cfl_q*/portfolio_001/seeds.csv",
    "study_cfl_ideal": "output/study/linkage_idealized/cfl_ideal_q*/portfolio_001/seeds.csv",
    "research_cfl": "output/research/linkage/*/portfolio_001/seeds.csv",
    "study_2r_dd": "output/study/revolute/*/portfolio_001/seeds.csv",
    "study_2r_remote": "output/study/revolute_parallel/*/portfolio_001/seeds.csv",
    "study_rcj": "output/study/rcj/*/portfolio_001/seeds.csv",
}
SAVED, SAVED_NUDGED = 60, 2
GAPS = 100  # linkage designs whose per-sample pair gaps are stored


def load_config(found, path: Path, overrides=()):
    """A config file as ``run.py`` reads it (its ``mechanism`` and ``output`` entries aside)."""

    values = read_config_file(path, overrides)
    values.pop("mechanism", None)
    values.pop("output", None)
    return found.config_from_mapping(found.split_settings(values)[0])


def saved(found, pattern: str, rng) -> list[tuple[float, ...]]:
    import csv

    rows = [row for path in sorted(ROOT.glob(pattern)) for row in csv.DictReader(path.open())]
    picked = rng.permutation(len(rows))[:SAVED] if rows else []
    out = []
    for i in picked:
        try:
            out.append(tuple(float(v) for v in found.read_design(rows[i])))
        except (KeyError, ValueError):
            continue
    return out


def designs(found, config, rng, pattern: str) -> list[tuple[float, ...]]:
    problem = MechanismProblem(found, config)
    out = []
    while len(out) < RANDOM:
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is not None:
            out.append(tuple(x))
    for x in saved(found, pattern, rng):
        out.append(x)
        try:
            steps = np.asarray(found.from_design(x, config), dtype=float)
        except (ValueError, KeyError):
            continue
        for _ in range(SAVED_NUDGED):
            nudged = problem.to_mm(np.clip(steps + rng.integers(-2, 3, problem.n_var) * (rng.random(problem.n_var) < 0.3),
                                           problem.xl, problem.xu))
            if nudged is not None:
                out.append(tuple(nudged))
    result = run_study(found, config, OptimizerSettings("ga", 60, 25, 0), workers=1)
    good = [tuple(c.x) for c in result.pareto][:FOUND]
    out += good
    for x in good:
        steps = np.asarray(found.from_design(x, config), dtype=float)
        for _ in range(NUDGED):
            nudged = problem.to_mm(np.clip(steps + rng.integers(-2, 3, problem.n_var) * (rng.random(problem.n_var) < 0.3), problem.xl, problem.xu))
            if nudged is not None:
                out.append(tuple(nudged))
    return out


def numbers(row: dict) -> dict[str, float]:
    return {k: float(v) for k, v in row.items()
            if isinstance(v, (int, float, np.floating, np.integer)) and not isinstance(v, bool)}


def main() -> int:
    rng = np.random.default_rng(2026_12_06)
    stored: dict[str, np.ndarray] = {}
    for name, (mech_name, path, overrides) in CONFIGS.items():
        found = mechanism(mech_name)
        config = load_config(found, ROOT / path, overrides)
        xs = designs(found, config, rng, SOURCES[name])
        rows, keys = [], set()
        for x in xs:
            e = found.evaluate(x, config)
            row = {} if e is None else {**{f"g:{k}": float(v) for k, v in e.constraints.items()},
                                        **{f"r:{k}": v for k, v in numbers(found.report(e)).items()}}
            rows.append(row)
            keys |= set(row)
        keys = sorted(keys)
        stored[f"{name}/x"] = np.array([np.pad(np.asarray(x, float), (0, 32 - len(x)), constant_values=np.nan)
                                        for x in xs])
        stored[f"{name}/keys"] = np.array(keys)
        stored[f"{name}/values"] = np.array([[row.get(k, np.nan) for k in keys] for row in rows])
        if mech_name == "linkage":
            from core.morphology.mechanism.linkage.design import decode
            from core.morphology.mechanism.linkage.motion import _gaps
            from core.optimization.linkage.evaluate import motion_settings

            settings = motion_settings(config)
            for i, x in enumerate(xs[::max(1, len(xs) // GAPS)]):
                i *= max(1, len(xs) // GAPS)
                try:
                    finger = decode(x, config.link_length_resolution_mm)
                    sweep = finger.sweep_pip(np.radians(np.arange(0.0, 181.0, 3.0)))
                    gaps = _gaps(finger, config.packaging, settings, sweep.b, sweep.bp, sweep.tip)
                except ValueError:
                    continue
                for pair, gap in gaps.items():
                    stored[f"{name}/gaps/{i}/{'|'.join(pair)}"] = np.asarray(gap, dtype=float)
        feasible = sum(1 for row in rows if row and max(v for k, v in row.items() if k.startswith("g:")) <= 0)
        print(f"{name}: {len(xs)} designs, {feasible} feasible", flush=True)
    out = Path(__file__).with_name("collision_reference.npz")
    np.savez_compressed(out, **stored)
    print(out, f"{out.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
