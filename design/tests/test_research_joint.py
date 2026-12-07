"""The research joint search of O, CoDe and Skeleton (scripts/research/hardware/joint.py, 2026-12-07)."""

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

    return {**read_config_file(ROOT / "scripts" / "research" / "hardware" / "joint.yaml"), **changes}


def a_design(base, config):
    from core.optimization.study import MechanismProblem

    problem = MechanismProblem(base, config)
    rng = np.random.default_rng(1)
    for _ in range(2000):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is not None and base.evaluate(x, config) is not None and base.evaluate(x, config).feasible:
            return x
    raise AssertionError("no feasible O found")


def test_one_finger_as_all_three_hands_at_os_thickness_changes_nothing():
    """At O's own thickness the same finger as O, CoDe and Skeleton has no path change, and its coverage three times."""

    limits = {"code_contact": 1.0, "code_base": 1.0, "skeleton": 1.0}
    base, config = joint.joint_config(settings(free_heights=False, limits_mm=limits), 3.0)
    x = a_design(base, config.o)
    found = joint.Joint(base, config)
    evaluation = found.evaluate(x * 3, config)
    assert evaluation.changes_mm == {name: 0.0 for name in joint.CHANGES}
    assert evaluation.total == pytest.approx(3 * float(base.report(base.evaluate(x, config.o))["c_pad_mean"]))
    assert evaluation.feasible
    assert found.to_design(found.from_design(x * 3, config), config) is not None


def test_a_thicker_pad_moves_the_contact_path_and_keeps_the_skeleton():
    """O's finger with thicker pads: its tip path kept (Delta_skel 0), its contact path moved, by more the thicker;
    the limits read per thickness."""

    base, config = joint.joint_config(settings(free_heights=False), 5.0)
    x = a_design(base, config.o)
    moved = []
    for h in (5.0, 7.0):
        base, config = joint.joint_config(settings(free_heights=False), h)
        evaluation = joint.Joint(base, config).evaluate(x * 3, config)
        assert evaluation.changes_mm["skeleton"] == 0.0
        moved.append(evaluation.changes_mm["code_contact"])
        assert config.limits_mm == {name: float(v) for name, v in settings()["limits_mm"][int(h)].items()}
    assert 0.0 < moved[0] < moved[1]
