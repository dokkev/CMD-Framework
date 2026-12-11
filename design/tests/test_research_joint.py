"""The research joint design of O, CoDe and Skeleton (scripts/research/hardware/joint.py, 2026-12-07)."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("joint", ROOT / "scripts" / "research" / "hardware" / "joint.py")
joint = importlib.util.module_from_spec(_spec)
sys.modules["joint"] = joint  # (its dataclasses look their module up)
_spec.loader.exec_module(joint)


def settings(**changes):
    from core.optimization.mechanism import read_config_file

    found = read_config_file(ROOT / "scripts" / "research" / "hardware" / "joint.yaml")
    # the pads as these tests were written (before 2026-12-10: each as deep as its own pins need, kept off the pins;
    # flush pads leave few random designs clear of the PIP servo)
    before = ["goal.pads.mount_policy=shallowest_supported", "goal.pads.proximal.mount_offset_mm=[0, 10]",
              "goal.pads.distal.mount_offset_mm=[0, 10]", "goal.collision.check.pads_and_own_pins=true",
              # and research's pins as then (before 2026-12-11: 6 mm, the linkage unchecked against the PIP servo)
              *(f"goal.collision.param.pivot_diameter_mm.{k}=6" for k in ("a", "a_prime", "b", "b_prime")),
              *(f"goal.collision.check.{k}=false" for k in ("a_pin_and_pip_servo", "b_prime_pin_and_pip_servo",
                                                           "b_pin_and_pip_servo", "a_b_prime_bar_and_pip_servo",
                                                           "a_pin_and_b_pin")),
              "goal.loss.linkage_bar_sagitta_max_mm=10"]
    return {**found, "set": [*found.get("set", ()), *before], **changes}


def a_design(base, config):
    from core.optimization.study import MechanismProblem

    problem = MechanismProblem(base, config)
    rng = np.random.default_rng(1)
    for _ in range(2000):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is not None and base.evaluate(x, config) is not None and base.evaluate(x, config).feasible:
            return x
    raise AssertionError("no feasible O found")


def test_the_change_comes_first_and_the_coverage_second():
    step = 0.1
    assert joint.lexicographic([0.3, 1.0], [0.1, 0.1], step) < joint.lexicographic([0.4, 1.0], [0.95, 0.95], step)
    assert joint.lexicographic([0.31, 1.0], [0.9, 0.9], step) < joint.lexicographic([0.29, 1.0], [0.5, 0.5], step)
    # O's coverage is second in both objectives, as each redesign's
    coverage = {"o": 0.7, "code_5": 0.6, "skeleton_5": 0.5}
    changes = {"code_5": 1.0, "skeleton_5": 0.4}
    assert joint.score(changes, coverage, "code", step) == pytest.approx(10 - 0.65)
    assert joint.score(changes, coverage, "skeleton", step) == pytest.approx(4 - 0.6)


def test_one_finger_as_every_hand_at_os_thickness_changes_nothing():
    """At O's own thickness the same finger as O and every redesign has no path change: each redesign's score is
    minus its coverage, which is O's."""

    base, config = joint.joint_config(settings(free_heights=False), [3.0])
    x = a_design(base, config.o)
    found = joint.Joint(base, config)
    assert found.hands == ("o", "code_3", "skeleton_3")
    evaluation = found.evaluate(x * 3, config)
    assert all(v == 0.0 for v in evaluation.changes_mm.values())
    coverage = float(base.report(base.evaluate(x, config.o))["c_pad_mean"])
    assert evaluation.code_score == pytest.approx(-coverage) and evaluation.skeleton_score == pytest.approx(-coverage)
    assert evaluation.feasible
    assert found.to_design(found.from_design(x * 3, config), config) is not None


def test_a_thicker_pad_moves_the_contact_path_and_keeps_the_skeleton():
    """O's finger with thicker pads: its tip path kept (Delta_skel 0), its contact path moved, by more the thicker."""

    base, config = joint.joint_config(settings(free_heights=False), [5.0, 7.0])
    x = a_design(base, config.o)
    found = joint.Joint(base, config)
    assert found.hands == ("o", "code_5", "skeleton_5", "code_7", "skeleton_7")
    changes = found.evaluate(x * 5, config).changes_mm
    assert changes["skeleton_5"] == changes["skeleton_7"] == 0.0
    assert 0.0 < changes["code_5"] < changes["code_7"]
    assert changes["code_5"] == max(changes["code_5:prox"], changes["code_5:base"])
    # the motion's change: no more than the whole path's from the proximal pad, plus the start's offset
    assert changes["code_5:motion"] <= changes["code_5:prox"] + changes["code_5:start"] + 1e-9
