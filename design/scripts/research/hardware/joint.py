#!/usr/bin/env python3
"""O, CoDe and Skeleton searched together for each thicker pad (research, 2026-12-07).

    python scripts/research/hardware/joint.py [scripts/research/hardware/joint.yaml] [--preset quick]
        [--thickness 7] [--workers 8]

One search per thickness ``h`` over three fingers at once (:class:`Joint`): O (3 mm pads), CoDe and Skeleton (``h``
mm pads, their finger length and pivot heights free as the redesigns'). The objective is the sum of the three pad
coverages; each finger meets its own constraints, CoDe keeps its contact path near O's (Delta^prox, Delta^base) and
Skeleton its fingertip path (Delta_skel), within ``limits_mm`` (joint.yaml). Writes, per thickness,
``<output>/h<h>/front.csv`` (every run's feasible best, one row a hand) and ``best.csv`` (the best's three hands).
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
STUDY2 = ROOT / "scripts" / "study" / "study2_morphology_adaptation"
for path in (ROOT, ROOT / "scripts" / "study", STUDY2):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import redesign as code  # noqa: E402
import shared  # noqa: E402
from core.optimization.analysis.contact_kinematics import _picklable, in_base_frame, path_change, paths  # noqa: E402
from core.optimization.mechanism import Mechanism, Objective, read_config_file  # noqa: E402
from core.optimization.optimizer import OptimizerSettings  # noqa: E402
from core.optimization.study import run_study  # noqa: E402

HANDS = ("o", "code", "skeleton")
CHANGES = ("code_contact", "code_base", "skeleton")
"""The path changes kept within limits: CoDe's contact path from the proximal pad and from F_1, Skeleton's tip path."""
FAR_MM = 100.0
"""A change's value where it has no path (a hand that does not pose its motion): far past any limit."""


@dataclass(frozen=True)
class JointConfig:
    """O's config, the redesigns' (both hands') and the limits on the path changes (mm)."""

    o: Any
    redesign: Any
    limits_mm: Mapping[str, float]
    resolution_mm: float
    objectives: tuple[str, ...] | None = None

    def of(self, hand: str):
        return self.o if hand == "o" else self.redesign


@dataclass(frozen=True)
class JointEvaluation:
    """The three hands' own evaluations (``None``: no design), their path changes (mm) and the constraints."""

    hands: Mapping[str, Any]
    coverage: Mapping[str, float]
    changes_mm: Mapping[str, float]
    g: tuple[float, ...]

    @property
    def feasible(self) -> bool:
        return all(value <= 0.0 for value in self.g)

    @property
    def total(self) -> float:
        return sum(self.coverage.values())


class Joint(Mechanism):
    """Three fingers of one mechanism (``base``) searched as one: the search coordinates and design vectors of O,
    CoDe and Skeleton one after another."""

    def __init__(self, base: Mechanism, config: JointConfig) -> None:
        self.base = base
        self.name, self.formulation = f"joint:{base.name}", f"{base.formulation}+joint-v1"
        self.variable_names = tuple(f"{hand}:{name}" for hand in HANDS for name in base.variable_names)
        self.constraint_names = (*(f"{hand}:{name}" for hand in HANDS for name in base.constraint_names),
                                 *(f"{name}_mm" for name in CHANGES))
        self.objectives = {"c_pad_total": Objective(lambda e: -e.total, "c_pad_total", "C_sum", "most_coverage",
                                                    True)}
        self._sizes = {hand: len(base.search_names(config.of(hand))) for hand in HANDS}

    # The coordinates and vectors: each hand's in turn.

    def _split(self, values: Sequence[float], sizes: Mapping[str, int]) -> dict[str, tuple[float, ...]]:
        out, start = {}, 0
        for hand in HANDS:
            out[hand] = tuple(float(v) for v in values[start:start + sizes[hand]])
            start += sizes[hand]
        return out

    def designs(self, x: Sequence[float]) -> dict[str, tuple[float, ...]]:
        """A joint design vector's three hands."""

        return self._split(x, {hand: len(self.base.variable_names) for hand in HANDS})

    def search_names(self, config):
        return tuple(f"{hand}:{name}" for hand in HANDS for name in self.base.search_names(config.of(hand)))

    def search_box(self, config):
        boxes = [self.base.search_box(config.of(hand)) for hand in HANDS]
        return tuple(v for low, _ in boxes for v in low), tuple(v for _, high in boxes for v in high)

    def search_steps(self, config):
        return tuple(v for hand in HANDS for v in self.base.search_steps(config.of(hand)))

    def to_design(self, coordinates, config):
        found = []
        for hand, part in self._split(coordinates, self._sizes).items():
            x = self.base.to_design(part, config.of(hand))
            if x is None:
                return None
            found.extend(x)
        return tuple(found)

    def from_design(self, x, config):
        return tuple(v for hand, part in self.designs(x).items() for v in self.base.from_design(part, config.of(hand)))

    def prepare(self, config) -> None:
        for hand in ("o", "code"):
            self.base.prepare(config.of(hand))

    def active_objectives(self, config):
        return ("c_pad_total",)

    def config_from_mapping(self, values):
        raise NotImplementedError("a joint config is built by joint.py")

    def config_to_json(self, config):
        return {"o": self.base.config_to_json(config.o), "redesign": self.base.config_to_json(config.redesign),
                "limits_mm": dict(config.limits_mm)}

    def config_from_json(self, values):
        raise NotImplementedError

    # A design.

    def evaluate(self, x, config) -> JointEvaluation | None:
        parts = self.designs(x)
        hands, coverage, found = {}, {}, {}
        for hand in HANDS:
            try:
                evaluation = self.base.evaluate(parts[hand], config.of(hand))
            except ValueError:
                return None
            if evaluation is None:
                return None
            hands[hand] = _picklable(evaluation)  # (sent back from the workers)
            value = self.base.report(evaluation).get("c_pad_mean")
            coverage[hand] = float(value) if value not in (None, "") and math.isfinite(float(value)) else 0.0
            found[hand] = paths(self.base, parts[hand], config.of(hand), evaluation)
        changes = path_changes(self.base, hands, found)
        g = (*(v for hand in HANDS for v in hands[hand].g),
             *(changes[name] - config.limits_mm[name] for name in CHANGES))
        return JointEvaluation(hands, coverage, changes, tuple(float(v) for v in g))

    def report(self, evaluation: JointEvaluation) -> dict[str, Any]:
        return {"c_pad_total": evaluation.total, **{f"c_pad_{hand}": evaluation.coverage[hand] for hand in HANDS},
                **{f"{name}_mm": evaluation.changes_mm[name] for name in CHANGES}}


def path_changes(base: Mechanism, hands: Mapping[str, Any], found: Mapping[str, Any]) -> dict[str, float]:
    """CoDe's contact path change from O's, seen from the proximal pad and from F_1, and Skeleton's tip path change
    (mm; :data:`FAR_MM` where a path is missing)."""

    o, code_found, skeleton = found["o"], found["code"], found["skeleton"]
    changes = {name: FAR_MM for name in CHANGES}
    if o is not None and code_found is not None:
        changes["code_contact"] = min(path_change(code_found["contact"], o["contact"], 1.0), FAR_MM)
        depth = {hand: float(base.report(hands[hand])["proximal_depth_mm"]) for hand in ("o", "code")}
        changes["code_base"] = min(path_change(in_base_frame(code_found["contact"], depth["code"]),
                                               in_base_frame(o["contact"], depth["o"]), 1.0), FAR_MM)
    if o is not None and skeleton is not None:
        changes["skeleton"] = min(path_change(skeleton["tip"], o["tip"], 1.0), FAR_MM)
    return changes


def joint_config(settings: Mapping[str, Any], thickness: float) -> tuple[Mechanism, JointConfig]:
    """O's config (the reference thickness) and the redesigns' (``thickness``) from joint.yaml's ``settings``."""

    flexion = f"goal.motion.required_flexion_deg={float(settings['required_flexion_deg']):g}"

    def heights(h: float) -> tuple[str, str]:
        return f"goal.pads.proximal.height_mm={h:g}", f"goal.pads.distal.height_mm={h:g}"

    base, o = shared.load_config(settings["config"], ROOT, None,
                                 (flexion, *heights(float(settings["reference_thickness_mm"]))))
    _, redesign = shared.load_config(settings["config"], ROOT, None,
                                     (flexion, *heights(thickness), *settings.get("redesign_set", ())))
    if settings.get("free_heights", False):
        redesign = code.free_heights(redesign)
    limits = settings["limits_mm"]
    if all(name in limits for name in CHANGES):  # one set for every thickness
        own = limits
    else:  # by thickness
        own = next((value for key, value in limits.items() if float(key) == float(thickness)), None)
        if own is None:
            raise ValueError(f"joint.yaml: no limits_mm for {thickness:g} mm")
    limits = {name: float(own[name]) for name in CHANGES}
    return base, JointConfig(o, redesign, limits, float(o.resolution_mm))


def warm_starts(base: Mechanism, settings: Mapping[str, Any]) -> list[tuple[float, ...]]:
    """The runs' first designs besides the random ones: each design of ``warm_from`` (an O search's seeds.csv)
    as all three hands (the same finger with thicker pads: its skeleton path kept)."""

    if not settings.get("warm_from"):
        return []
    import csv

    with (ROOT / settings["warm_from"]).open(encoding="utf-8", newline="") as stream:
        designs = [tuple(base.read_design(row)) for row in csv.DictReader(stream)]
    return [x * len(HANDS) for x in designs]


def rows_of(joint: Joint, x, evaluation: JointEvaluation, head: Mapping[str, Any]) -> list[dict[str, Any]]:
    """One row per hand: its own report and the joint values."""

    rows = []
    for hand, part in joint.designs(x).items():
        own = joint.base.report(evaluation.hands[hand])
        rows.append({**head, "hand": hand, "c_pad_total": evaluation.total, **joint.report(evaluation),
                     "c_pad_mean": evaluation.coverage[hand], "ma_wc": own.get("ma_wc"),
                     "q_max_deg": own.get("q_max_deg"), "finger_length_mm": own.get("finger_length_mm"),
                     "bar_a_bp_sagitta_mm": own.get("bar_a_bp_sagitta_mm"),
                     "bar_ap_b_sagitta_mm": own.get("bar_ap_b_sagitta_mm"),
                     **dict(zip(joint.base.variable_names, part))})
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("config", nargs="?", default=str(Path(__file__).with_name("joint.yaml")))
    ap.add_argument("--preset", default="quick")
    ap.add_argument("--thickness", type=float, nargs="+")
    ap.add_argument("--workers", type=int)
    args = ap.parse_args(argv)
    settings = read_config_file(Path(args.config))
    preset = settings["presets"][args.preset]
    workers = args.workers or int(settings.get("workers", 1))
    out_root = ROOT / settings["output"] / args.preset
    for thickness in args.thickness or [float(h) for h in settings["thickness_mm"]]:
        base, config = joint_config(settings, thickness)
        joint = Joint(base, config)
        out = out_root / f"h{thickness:g}"
        out.mkdir(parents=True, exist_ok=True)
        front, best = [], None
        options = {"stall_generations": int(preset["stall_generations"])} if preset.get("stall_generations") else {}
        warm = warm_starts(base, settings)
        for seed in preset["seeds"]:
            started = time.time()
            result = run_study(joint, config, OptimizerSettings(preset["algorithm"], int(preset["population"]),
                                                                int(preset["generations"]), int(seed), options),
                               initial_designs=warm, workers=workers)
            head = {"thickness_mm": thickness, "seed": seed, "evaluations": result.evaluation_count}
            for candidate in result.pareto:
                front.extend(rows_of(joint, candidate.x, candidate.evaluation, head))
                if best is None or candidate.evaluation.total > best[1].total:
                    best = (candidate.x, candidate.evaluation, head)
            done = (f"C_sum {result.pareto[0].evaluation.total:.3f}" if result.pareto else "no feasible design")
            print(f"h {thickness:g} mm seed {seed}: {done}, {result.evaluation_count} evaluations, "
                  f"{time.time() - started:.0f} s", flush=True)
        shared.write_csv(out / "front.csv", front)
        if best is not None:
            shared.write_csv(out / "best.csv", rows_of(joint, *best))
            e = best[1]
            print(f"  best: C_O {e.coverage['o']:.3f}  C_CoDe {e.coverage['code']:.3f}  "
                  f"C_Skeleton {e.coverage['skeleton']:.3f}  Delta^prox {e.changes_mm['code_contact']:.2f}  "
                  f"Delta^base {e.changes_mm['code_base']:.2f}  Delta_skel {e.changes_mm['skeleton']:.2f} mm",
                  flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
