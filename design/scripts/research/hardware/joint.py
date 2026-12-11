#!/usr/bin/env python3
"""O, CoDe and Skeleton designed together (research, 2026-12-07).

    python scripts/research/hardware/joint.py [scripts/research/hardware/joint.yaml] [--preset quick]
        [--thickness 5 7 9] [--workers 8]

One search over O (3 mm pads) and, for each thicker pad ``h``, its CoDe and Skeleton redesigns (their finger length
and pivot heights free as the redesigns'; :class:`Joint`): one O, chosen for how little its redesigns change. The
changes come first, the coverage second (user, 2026-12-07: the change matters more), in two objectives (NSGA-II), no
limit on any change:

- CoDe: the least change of its contact paths from O's (the larger of Delta^prox, seen from the proximal pad, and
  Delta^base, seen from F_1: MO-Pad's form), summed over the thicknesses; second, the mean C_pad of O and the CoDe
  hands. The path's change once it starts where O's does (its motion alone, ``contact_kinematics.anchored``) and its
  start's offset are reported, not searched (2026-12-07, user: tried as the objective; with the object held in the
  hand's frame its offset turns into the distal face's normal offset, and MO-Pad erred least in the experiments);
- Skeleton: the least change of its fingertip paths from O's (Delta_skel), summed; second, the mean C_pad of O and
  the Skeleton hands.

"Second" is lexicographic: each change counts in steps of ``change_step_mm`` and the mean coverage (below 1) is taken
off the sum, so a step less change anywhere beats any coverage, and coverage decides within a step. Each finger
still meets its own constraints.

Writes ``<output>/<preset>/front.csv``: every run's front, one row a design (each hand's coverage and changes, its
design vector).
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
STUDY2 = ROOT / "scripts" / "study" / "study2_morphology_adaptation"
for path in (ROOT, ROOT / "scripts" / "study", STUDY2):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import redesign as code  # noqa: E402
import shared  # noqa: E402
from core.optimization.analysis.contact_kinematics import _picklable, anchored, in_base_frame, path_change, paths  # noqa: E402
from core.optimization.mechanism import Mechanism, Objective, read_config_file  # noqa: E402
from core.optimization.optimizer import OptimizerSettings  # noqa: E402
from core.optimization.study import run_study  # noqa: E402

FAR_MM = 100.0
"""A change's value where it has no path (a hand that does not pose its motion)."""


@dataclass(frozen=True)
class JointConfig:
    """O's config, each thickness's redesign config (CoDe's and Skeleton's) and the change's step (mm)."""

    o: Any
    redesigns: Mapping[float, Any]
    change_step_mm: float
    resolution_mm: float
    objectives: tuple[str, ...] | None = None

    @property
    def hands(self) -> tuple[str, ...]:
        return ("o", *(f"{kind}_{h:g}" for h in self.redesigns for kind in ("code", "skeleton")))

    def of(self, hand: str):
        return self.o if hand == "o" else self.redesigns[float(hand.split("_")[1])]


@dataclass(frozen=True)
class JointEvaluation:
    """Each hand's own evaluation, coverage and path change from O's (mm), the objectives and the constraints."""

    hands: Mapping[str, Any]
    coverage: Mapping[str, float]
    changes_mm: Mapping[str, float]
    """CoDe: the larger of Delta^prox and Delta^base (``<hand>``), the two apart (``<hand>:prox``, ``<hand>:base``),
    its motion's alone (``<hand>:motion``) and its start's offset (``<hand>:start``); Skeleton: Delta_skel."""
    code_score: float
    skeleton_score: float
    g: tuple[float, ...]

    @property
    def feasible(self) -> bool:
        return all(value <= 0.0 for value in self.g)


def lexicographic(changes_mm: Sequence[float], coverages: Sequence[float], step_mm: float) -> float:
    """The changes first, each in ``step_mm`` steps, summed; the mean coverage second (below 1: a step less change
    anywhere beats any coverage)."""

    return sum(round(change / step_mm) for change in changes_mm) - sum(coverages) / len(coverages)


def score(changes: Mapping[str, float], coverage: Mapping[str, float], kind: str, step_mm: float) -> float:
    """``kind``'s (``code``, ``skeleton``) objective: its hands' changes, then the coverage of O and its hands."""

    hands = [hand for hand in coverage if hand.startswith(f"{kind}_")]
    return lexicographic([changes[hand] for hand in hands], [coverage["o"], *(coverage[hand] for hand in hands)],
                         step_mm)


class Joint(Mechanism):
    """The hands of one mechanism (``base``) searched as one: their search coordinates and design vectors one after
    another (:attr:`JointConfig.hands`)."""

    def __init__(self, base: Mechanism, config: JointConfig) -> None:
        self.base, self.hands = base, config.hands
        self.name, self.formulation = f"joint:{base.name}", f"{base.formulation}+joint-v2"
        self.variable_names = tuple(f"{hand}:{name}" for hand in self.hands for name in base.variable_names)
        self.constraint_names = tuple(f"{hand}:{name}" for hand in self.hands for name in base.constraint_names)
        self.objectives = {
            "code": Objective(lambda e: e.code_score, "code", "F_CoDe", "least_code_change", True),
            "skeleton": Objective(lambda e: e.skeleton_score, "skeleton", "F_Skel", "least_skeleton_change", True)}
        self._sizes = {hand: len(base.search_names(config.of(hand))) for hand in self.hands}

    def _split(self, values: Sequence[float], sizes: Mapping[str, int]) -> dict[str, tuple[float, ...]]:
        out, start = {}, 0
        for hand in self.hands:
            out[hand] = tuple(float(v) for v in values[start:start + sizes[hand]])
            start += sizes[hand]
        return out

    def designs(self, x: Sequence[float]) -> dict[str, tuple[float, ...]]:
        """A joint design vector's hands."""

        return self._split(x, {hand: len(self.base.variable_names) for hand in self.hands})

    def search_names(self, config):
        return tuple(f"{hand}:{name}" for hand in self.hands for name in self.base.search_names(config.of(hand)))

    def search_box(self, config):
        boxes = [self.base.search_box(config.of(hand)) for hand in self.hands]
        return tuple(v for low, _ in boxes for v in low), tuple(v for _, high in boxes for v in high)

    def search_steps(self, config):
        return tuple(v for hand in self.hands for v in self.base.search_steps(config.of(hand)))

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
        for own in (config.o, *config.redesigns.values()):
            self.base.prepare(own)

    def active_objectives(self, config):
        return tuple(self.objectives)

    def config_from_mapping(self, values):
        raise NotImplementedError("a joint config is built by joint.py")

    def config_to_json(self, config):
        return {"o": self.base.config_to_json(config.o),
                "redesigns": {f"{h:g}": self.base.config_to_json(c) for h, c in config.redesigns.items()},
                "change_step_mm": config.change_step_mm}

    def config_from_json(self, values):
        raise NotImplementedError

    def evaluate(self, x, config) -> JointEvaluation | None:
        parts = self.designs(x)
        hands, coverage, found = {}, {}, {}
        for hand in self.hands:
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
        code_score, skeleton_score = (score(changes, coverage, kind, config.change_step_mm)
                                      for kind in ("code", "skeleton"))
        g = tuple(float(v) for hand in self.hands for v in hands[hand].g)
        return JointEvaluation(hands, coverage, changes, code_score, skeleton_score, g)

    def report(self, evaluation: JointEvaluation) -> dict[str, Any]:
        return {"c_pad_o": evaluation.coverage["o"], "code_score": evaluation.code_score,
                "skeleton_score": evaluation.skeleton_score,
                **{f"c_pad_{hand}": evaluation.coverage[hand] for hand in self.hands if hand != "o"},
                **{f"change_{hand}_mm": value for hand, value in evaluation.changes_mm.items()}}


def path_changes(base: Mechanism, hands: Mapping[str, Any], found: Mapping[str, Any]) -> dict[str, float]:
    """Each redesign's change from O (mm; :data:`FAR_MM` where a path is missing): CoDe's the larger of its contact
    path's from the proximal pad and from F_1 (``<hand>``; the two apart, ``<hand>:prox`` and ``<hand>:base``; its
    motion's alone, the path once it starts at O's start, ``<hand>:motion``; its start's offset, ``<hand>:start``);
    Skeleton's its fingertip path's."""

    o = found["o"]
    depth_o = float(base.report(hands["o"])["proximal_depth_mm"])
    changes = {}
    for hand, own in found.items():
        if hand == "o":
            continue
        if hand.startswith("skeleton_"):
            changes[hand] = FAR_MM if o is None or own is None else min(path_change(own["tip"], o["tip"], 1.0), FAR_MM)
            continue
        motion = start = prox = base_change = FAR_MM
        if o is not None and own is not None:
            motion = min(path_change(anchored(own["contact"], o["contact"]), o["contact"], 1.0), FAR_MM)
            start = min(float(math.dist(own["contact"][0], o["contact"][0])), FAR_MM)
            depth = float(base.report(hands[hand])["proximal_depth_mm"])
            prox = min(path_change(own["contact"], o["contact"], 1.0), FAR_MM)
            base_change = min(path_change(in_base_frame(own["contact"], depth),
                                          in_base_frame(o["contact"], depth_o), 1.0), FAR_MM)
        changes[f"{hand}:prox"], changes[f"{hand}:base"] = prox, base_change
        changes[f"{hand}:motion"], changes[f"{hand}:start"] = motion, start
        changes[hand] = max(prox, base_change)
    return changes


def joint_config(settings: Mapping[str, Any], thicknesses: Sequence[float]) -> tuple[Mechanism, JointConfig]:
    """O's config (the reference thickness) and each thickness's redesign config, from joint.yaml's ``settings``."""

    flexion = (f"goal.motion.required_flexion_deg={float(settings['required_flexion_deg']):g}",
               *settings.get("set", ()))  # (``set``: every hand's overrides)

    def heights(h: float) -> tuple[str, str]:
        return f"goal.pads.proximal.height_mm={h:g}", f"goal.pads.distal.height_mm={h:g}"

    base, o = shared.load_config(settings["config"], ROOT, None,
                                 (*flexion, *heights(float(settings["reference_thickness_mm"]))))
    redesigns = {}
    for h in thicknesses:
        _, own = shared.load_config(settings["config"], ROOT, None,
                                    (*flexion, *heights(float(h)), *settings.get("redesign_set", ())))
        redesigns[float(h)] = code.free_heights(own) if settings.get("free_heights", False) else own
    return base, JointConfig(o, redesigns, float(settings["change_step_mm"]), float(o.resolution_mm))


def warm_starts(base: Mechanism, settings: Mapping[str, Any], hands: Sequence[str]) -> list[tuple[float, ...]]:
    """The runs' starts beside the random designs: each design of ``warm_from`` (an O search's seeds.csv) as every
    hand (the same finger with thicker pads: its skeleton path kept), and every design of ``warm_front`` (earlier
    joint runs' front.csv files, made with the same hands), to carry a search on."""

    designs = []
    if settings.get("warm_from"):
        with (ROOT / settings["warm_from"]).open(encoding="utf-8", newline="") as stream:
            designs += [tuple(base.read_design(row)) * len(hands) for row in csv.DictReader(stream)]
    for path in settings.get("warm_front") or ():
        with (ROOT / path).open(encoding="utf-8", newline="") as stream:
            designs += [tuple(float(v) for hand in hands for v in row[f"x_{hand}"].split(";"))
                        for row in csv.DictReader(stream)]
    return designs


def row_of(joint: Joint, x, evaluation: JointEvaluation, head: Mapping[str, Any]) -> dict[str, Any]:
    """One design: the joint values, each hand's MA and its design vector (``;``-joined)."""

    return {**head, **joint.report(evaluation),
            **{f"ma_{hand}": joint.base.report(evaluation.hands[hand]).get("ma_wc") for hand in joint.hands},
            **{f"x_{hand}": ";".join(f"{v:.6g}" for v in part) for hand, part in joint.designs(x).items()}}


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
    out = ROOT / settings["output"] / args.preset
    out.mkdir(parents=True, exist_ok=True)
    thicknesses = args.thickness or [float(h) for h in settings["thickness_mm"]]
    base, config = joint_config(settings, thicknesses)
    joint = Joint(base, config)
    warm = warm_starts(base, {**settings, **{k: preset[k] for k in ("warm_front",) if k in preset}}, joint.hands)
    rows = []
    for seed in preset["seeds"]:
        started = time.time()
        result = run_study(joint, config, OptimizerSettings(preset["algorithm"], int(preset["population"]),
                                                            int(preset["generations"]), int(seed)),
                           initial_designs=warm, workers=workers)
        head = {"seed": seed, "thickness_mm": ";".join(f"{h:g}" for h in thicknesses)}
        rows += [row_of(joint, c.x, c.evaluation, head) for c in result.pareto]
        print(f"seed {seed}: {len(result.pareto)} on the front, {result.evaluation_count} evaluations, "
              f"{time.time() - started:.0f} s", flush=True)
    shared.write_csv(out / "front.csv", rows)
    print(f"{len(rows)} designs -> {out / 'front.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
