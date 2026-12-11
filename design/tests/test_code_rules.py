"""The rules every mechanism's code keeps, checked on the code itself (the
rule table is in the repository's ``CLAUDE.md``, "Code rules (design/)").

The formulation is ``report/KiT/study0/formulation.md``; these checks hold the
code to one implementation of each of its quantities, one touching tolerance,
one naming of constraints and columns, and one way to write a fixed value.
"""

from __future__ import annotations

import ast
import copy
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest

import core.evaluation
from core.evaluation import evaluation_poses_rad
from core.optimization.mechanism import MECHANISMS, mechanism, read_config_file

DESIGN = Path(__file__).resolve().parents[1]
CORE = DESIGN / "core"
DATA = Path(__file__).resolve().parent / "data"

# The code of one mechanism (its geometry, its motion samples, its checks):
# what a new mechanism copies.
MECHANISM_CODE = sorted(
    path
    for folder in (CORE / "morphology" / "mechanism",
                   *(CORE / "optimization" / name for name in ("linkage", "revolute", "revolute_parallel", "rcj")))
    for path in folder.rglob("*.py")
)
TOLERANCE_OWNER = CORE / "morphology" / "packaging" / "hardware.py"


def _trees():
    for path in MECHANISM_CODE:
        yield path.relative_to(DESIGN), ast.parse(path.read_text(encoding="utf-8"))


# One implementation per quantity ------------------------------------------------------------------------------------

def test_a_mechanism_does_not_compute_the_formulations_quantities_itself():
    shared = set(core.evaluation.__all__)
    found = []
    for path, tree in _trees():
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in shared:
                found.append(f"{path}:{node.lineno} defines {node.name}: call core.evaluation.{node.name} instead")
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "gradient":
                found.append(f"{path}:{node.lineno} differentiates a motion itself: give core.evaluation.MotionSamples "
                             "the actuator angle and call core.evaluation.worst_mechanical_advantage")
    assert not found, "\n".join(found)


def test_a_mechanism_takes_the_touching_tolerance_from_the_packaging():
    def near_touching(node) -> bool:
        return isinstance(node, ast.Constant) and isinstance(node.value, float) and 1e-7 <= node.value <= 1e-5

    found = []
    for path, tree in _trees():
        for node in tree.body:  # a module's own tolerance constant
            if isinstance(node, (ast.Assign, ast.AnnAssign)) and near_touching(node.value):
                found.append(f"{path}:{node.lineno}")
        for node in ast.walk(tree):  # a gap compared with a written-out -1e-6
            if isinstance(node, ast.Compare):
                for side in (node.left, *node.comparators):
                    if isinstance(side, ast.UnaryOp) and isinstance(side.op, ast.USub) and near_touching(side.operand):
                        found.append(f"{path}:{node.lineno}")
    assert not found, ("a touching tolerance written out; import MARGIN_TOLERANCE_MM from "
                       f"{TOLERANCE_OWNER.relative_to(DESIGN)} instead: " + ", ".join(found))


# Constraints and report columns, on evaluated designs of every mechanism ---------------------------------------------

_spec = importlib.util.spec_from_file_location("make_collision_reference", DATA / "make_collision_reference.py")
_maker = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_maker)

CATEGORIES = ("bounds_", "static_", "motion_")
MOTION_NAMES = ("f_motion_deg", "gamma_range_deg", "ma_min")
SHARED_COLUMNS = ("c_pad_mean", "ma_wc", "q_max_deg", "valid_reach_deg", "q_req_deg", "gamma_min_deg", "gamma_max_deg")
REPLACED_COLUMNS = {"pad_coverage", "torque_ratio_max", "curl_deg", "phi_max_deg", "safe_reach_deg", "eps_E", "eps_Q"}


def _is_static(name: str) -> bool:
    return name.startswith(("bounds_", "static_"))


@pytest.fixture(scope="module", params=list(_maker.CONFIGS))
def evaluated(request):
    """A mechanism, its config and the evaluations of some of its stored designs."""

    mech_name, path, overrides = _maker.CONFIGS[request.param]
    found = mechanism(mech_name)
    config = _maker.load_config(found, _maker.ROOT / path, overrides)
    designs = np.load(DATA / "collision_reference.npz")[f"{request.param}/x"][:60]
    evaluations = [found.evaluate(tuple(float(v) for v in x[~np.isnan(x)]), config) for x in designs]
    return found, config, [e for e in evaluations if e is not None]


@pytest.mark.parametrize("name", sorted(MECHANISMS))
def test_a_constraint_is_named_by_its_category(name):
    names = mechanism(name).constraint_names
    stray = [n for n in names if not n.startswith(CATEGORIES) and n not in MOTION_NAMES]
    assert not stray, (f"{name}: name {stray} by category: bounds_* (morphology range), static_* (F_static), "
                       f"motion_* or one of {MOTION_NAMES}")
    assert set(MOTION_NAMES) <= set(names)  # every mechanism reports the same motion constraints


def test_an_evaluation_carries_exactly_its_mechanisms_constraints(evaluated):
    found, _, evaluations = evaluated
    assert evaluations
    for e in evaluations:
        assert set(e.constraints) == set(found.constraint_names)


def test_a_design_that_fails_statically_never_passes_a_motion_constraint(evaluated):
    _, _, evaluations = evaluated
    for e in evaluations:
        if any(value > 0.0 for name, value in e.constraints.items() if _is_static(name)):
            unswept = {name: value for name, value in e.constraints.items() if not _is_static(name)}
            assert all(value > 0.0 for value in unswept.values()), unswept


def test_every_mechanism_reports_the_formulations_columns_in_degrees_and_mm(evaluated):
    found, config, evaluations = evaluated
    goal = getattr(config, "goal", config)
    q_req = goal.required_rom_rad
    poses = evaluation_poses_rad(q_req)
    posed = [e for e in evaluations if len(e.poses) == len(poses) and all(p.finger_length_mm > 0.0 for p in e.poses)]
    assert posed
    for e in posed[:5]:
        row = found.report(e)
        assert set(SHARED_COLUMNS) <= set(row)
        assert not REPLACED_COLUMNS & set(row)
        assert {found.objectives[name].column for name in found.active_objectives(goal)} <= set(row)
        assert row["q_req_deg"] == pytest.approx(math.degrees(q_req))
        assert math.radians(row["q_max_deg"]) <= math.pi + 1e-9
        # C_pad = (c_1 + c_2) / L_f(q), c_1 = c_2 the common length, at each pose of Q_eval; their mean (A.5.1).
        coverages = []
        for k, q in enumerate(poses, start=1):
            assert row[f"q_eval{k}_deg"] == pytest.approx(math.degrees(q))
            assert row[f"c_pad_eval{k}"] == pytest.approx(2.0 * row[f"c_common_eval{k}_mm"] / row[f"lf_eval{k}_mm"])
            coverages.append(row[f"c_pad_eval{k}"])
        assert row["c_pad_mean"] == pytest.approx(sum(coverages) / len(coverages))


# The config file ----------------------------------------------------------------------------------------------------

CONFIG_FILES = ["scripts/optimize/prototype/config.yaml", "scripts/research/cfl.yaml",
                *sorted(str(path.relative_to(DESIGN)) for path in (DESIGN / "scripts" / "study").glob("*.yaml")
                        if path.name != "base.yaml")]
SHAPE_SWITCHES = {
    # Entries that still read a number as "held" and a list as "searched". No new one: a held value is [a, a].
    "goal.pads.proximal.length_mm", "goal.pads.distal.length_mm",
    "goal.pads.proximal.mount_offset_mm", "goal.pads.distal.mount_offset_mm",
    "goal.pads.extension_mm",
}


def _load(values):
    values = copy.deepcopy(values)
    found = mechanism(values.pop("mechanism"))
    values.pop("output", None)
    return found.config_from_mapping(found.split_settings(values)[0])


def _tables(node, path=()):
    if isinstance(node, dict):
        yield path
        for key, value in node.items():
            yield from _tables(value, path + (key,))


def _leaves(node, path=()):
    if isinstance(node, dict):
        for key, value in node.items():
            yield from _leaves(value, path + (key,))
    else:
        yield path, node


def _at(values, path):
    for key in path:
        values = values[key]
    return values


def _number(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


@pytest.mark.parametrize("file", CONFIG_FILES)
def test_an_unknown_entry_in_any_table_is_an_error(file):
    values = read_config_file(DESIGN / file)
    _load(values)
    accepted = []
    for path in _tables(values):
        if path[:3] == ("solver", "optimizer", "presets"):  # read by the optimizer's own settings, a preset at a time
            continue
        changed = copy.deepcopy(values)
        _at(changed, path)["no_such_entry"] = 1
        try:
            _load(changed)
        except ValueError:
            continue
        accepted.append(".".join(path) or "(top level)")
    assert not accepted, f"an unknown entry passes unnoticed in {accepted}: read the table through goal._Table and call done()"


@pytest.mark.parametrize("file", CONFIG_FILES)
def test_a_number_and_a_range_are_not_two_spellings_of_one_entry(file):
    values = read_config_file(DESIGN / file)
    switches = set()
    for path, leaf in _leaves(values):
        if path[0] != "goal":
            continue
        if _number(leaf):
            other = [leaf, leaf]
        elif isinstance(leaf, list) and len(leaf) == 2 and _number(leaf[0]):
            other = leaf[0]
        else:
            continue
        changed = copy.deepcopy(values)
        _at(changed, path[:-1])[path[-1]] = other
        try:
            _load(changed)
        except (ValueError, TypeError):
            continue
        switches.add(".".join(path))
    new = switches - SHAPE_SWITCHES
    assert not new, f"{sorted(new)} reads both a number and a list: take a range only, a held value is [a, a]"
