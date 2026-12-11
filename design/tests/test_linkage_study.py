"""The linkage study: the goal / solver config and what it changes."""

from __future__ import annotations

import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest

from core.morphology.mechanism.linkage import Finger
from core.morphology.mechanism.linkage.packaging import (
    LinkagePackaging,
    checked_pairs,
    distal_pad_polygon,
    pad_margins,
    pad_spans,
    proximal_pad_polygon,
)
from core.morphology.packaging.shapes import separation
from core.morphology.mechanism.linkage.design import VARIABLE_NAMES, decode
from core.optimization.mechanism import mechanism, read_config_file
from core.optimization.study import load_yaml

import oracles

CONFIG = Path(__file__).resolve().parents[1] / "scripts" / "optimize" / "prototype" / "config.yaml"
MECHANISM = mechanism("linkage")
X = (40.6, 66.0, 0.0, 44.4, 12.1, 56.9, 6.0, 10.0, 33.9, 0.0, -7.0, -12.1)
"""A feasible design of a short run (linkage-v10, 2026-11-04): both pads on
their link lines, the proximal one short of A, the distal one past B."""
TRIMMED = X
""":data:`X`, none of its pads past where its face meets the other's at the
required flexion."""


PINNED = (  # the hardware these tests were written for (pivots 6/10/6/6 mm, 5 mm pads)
    "goal.pads.proximal.mount_offset_mm=[0, 10]", "goal.pads.distal.mount_offset_mm=[0, 10]",
    "goal.collision.check.pads_and_own_pins=true",  # before 2026-12-10: depth searched, pads kept off the pins
    "goal.pads.extend_past_pivots=false", 
    "goal.link.oa_ratio=[null, null]", "goal.link.bc_ratio=[null, null]", 
    "goal.collision.param.pivot_diameter_mm.a=6", "goal.collision.param.pivot_diameter_mm.a_prime=10", "goal.collision.param.pivot_diameter_mm.b=6", "goal.collision.param.pivot_diameter_mm.b_prime=6", "goal.pads.proximal.height_mm=5", "goal.pads.distal.height_mm=5", "goal.link.finger_length_mm=[90, 110]", "goal.alignment.contact_faces=false", "goal.pads.proximal.length_mm=[20, null]",
          "goal.pads.distal.length_mm=[25, null]", "goal.collision.check.a_pin_and_pip_servo=false",
          "goal.collision.check.a_pin_and_a_prime_pin=true",
          "goal.hardware.pip_servo.tilt_angle_deg=[10, 10]",
          "goal.hardware.pip_servo.tilt_step_deg=1", "goal.pads.proximal.past_icr_max_mm=null",
          "goal.link.distal_length_mm=[25, null]", "goal.link.joint_span_ratio=[null, null]",
          "goal.link.proximal_length_ratio=[null, null]", "goal.link.distal_length_ratio=[null, null]",
          "solver.optimizer.preset=search", "goal.pads.on_links=false",
          # the two objectives and straight, line-wide bars off the servo's layer (before 2026-12-06)
          "solver.objectives=[c_pad_mean, ma_wc]", "solver.optimizer.presets.search.algorithm=[nsga2, smsemoa]",
          "goal.loss.linkage_occlusion_width_mm=0", "goal.loss.linkage_bar_sagitta_max_mm=0",
          "goal.collision.check.a_b_prime_bar_and_pip_servo=false", "goal.pads.extension_mm=null",
          "goal.transmission.ma_min=0.2", "solver.optimizer.presets.search.generations=1000", "solver.optimizer.presets.search.options={}")
"""The study these tests were written for, whatever the config file now asks."""


def load(*overrides: str):
    return load_yaml(MECHANISM, CONFIG, (*PINNED, *overrides))[0]


def test_the_goal_sets_the_packaging_and_requirements():
    config, settings = load_yaml(MECHANISM, CONFIG, PINNED)
    packaging = config.packaging
    assert (settings.algorithm, settings.population_size, settings.generations, settings.seed) == ("nsga2", 200, 1000, 0)
    assert config.seeds == (0, 1, 2)
    assert config.objectives == ("c_pad_mean", "ma_wc")
    assert math.degrees(config.required_rom_rad) == pytest.approx(150.0)
    assert config.extended_length_bounds_mm == (90.0, 110.0)
    assert [math.degrees(v) for v in config.transmission_angle_range_rad] == pytest.approx([30.0, 150.0])
    assert config.pip_servo_tilt_rad == pytest.approx(math.radians(10.0))
    assert config.bounds["bc_length_mm"] == (25.0, 110.0)
    # Pivots at their own sizes, the pads mounted on the link lines, no clearance anywhere.
    assert [packaging.pivot_radius_mm(p) for p in ("a", "ap", "b", "bp")] == [3.0, 5.0, 3.0, 3.0]
    assert packaging.ap_clearance_diameter_mm == 10.0
    assert packaging.interface_offset_mm("proximal_pad") == 0.0 and packaging.interface_offset_mm("distal_pad") == 0.0
    assert not hasattr(packaging, "body_clearance_mm") and packaging.mcp_pad_clearance_mm == 0.0
    assert packaging.proximal_pad_start_mm == packaging.mcp_servo.radius_mm
    assert not packaging.pip_servo_above_oa and packaging.pip_servo_pad_check and packaging.overlap_depth
    # With pad_coverage the pads are capped at their max (null: the finger's max).
    assert packaging.proximal_pad.max_length_mm == 110.0
    assert config.minimum_proximal_support_mm == 20.0 and config.minimum_distal_support_mm == 25.0
    # The reference point in minimized terms: coverage negated.
    assert MECHANISM.hypervolume_reference(config) == {"c_pad_mean": 0.0, "ma_wc": 0.0}


def test_a_misspelt_or_missing_entry_is_an_error():
    values = read_config_file(CONFIG)
    values.pop("mechanism")  # run.py's, as it reads it
    values["goal"]["motion"]["dip_flexion"] = 150
    with pytest.raises(ValueError, match="goal.motion.dip_flexion"):
        MECHANISM.config_from_mapping(MECHANISM.split_settings(values)[0])
    values = read_config_file(CONFIG)
    values.pop("mechanism")
    del values["goal"]["pads"]["distal"]["height_mm"]
    with pytest.raises(ValueError, match="goal.pads.distal.height_mm"):
        MECHANISM.config_from_mapping(MECHANISM.split_settings(values)[0])


def test_the_tilt_is_fixed_or_searched_in_whole_degrees():
    from core.optimization.linkage import search
    from core.optimization.study import MechanismProblem

    fixed = load("goal.hardware.pip_servo.tilt_angle_deg=[20.25, 20.25]")  # off the grid: kept as it is
    assert fixed.bounds["servo_tilt_deg"] == (20.25, 20.25)
    problem = MechanismProblem(MECHANISM, fixed)
    x = problem.to_mm(np.round((problem.xl + problem.xu) / 2))
    assert x is None or dict(zip(VARIABLE_NAMES, x))["servo_tilt_deg"] == 20.25
    searched = load("goal.hardware.pip_servo.tilt_angle_deg=[10, 30.5]")
    assert searched.pip_servo_tilt_rad is None and list(search.tilts_deg(searched)) == list(range(10, 31))
    assert MechanismProblem(MECHANISM, searched).xu[search.SEARCH_NAMES.index("servo_tilt_from_min_deg")] == 20


def test_the_pads_mount_on_their_link_lines():
    # The mounting surface on O-A and B-C (offset 0), the 5 mm thickness palmar of it.
    config = load()
    linkage = decode(X, config.link_length_resolution_mm)
    proximal = proximal_pad_polygon(linkage, config.packaging)
    assert proximal[:, 1].max() == pytest.approx(0.0)
    assert proximal[:, 1].min() == pytest.approx(-5.0)
    b, c = linkage.joint.b, linkage.tip
    distal = distal_pad_polygon(linkage, config.packaging, np.array([[b.x_mm, b.z_mm]]), np.array([[c.x_mm, c.z_mm]]))
    assert distal[0, :, 1].max() == pytest.approx(b.z_mm, abs=0.05)  # B-C barely tilted
    assert MECHANISM.evaluate(X, config).distal_depth_mm == pytest.approx(5.0)


def test_the_removed_carrier_and_pad_hangs_are_ignored_in_a_goal():
    # The pads are the contact interface spaces: no carrier, no hang to choose.
    config = load("goal.collision.check.distal_carrier_and_pip_servo=true",
                  "goal.collision.check.a_pin_and_proximal_pad=false",
                  "goal.collision.param.distal_carrier_height_mm=4", "goal.pads.distal.drop_mm=[0, 1]")
    assert config.packaging == load().packaging and config.bounds == load().bounds
    linkage = decode(X, config.link_length_resolution_mm)
    b, c = (np.array([[point.x_mm, point.z_mm]]) for point in (linkage.joint.b, linkage.tip))
    assert not any("carrier" in name for pair in pad_margins(linkage, config.packaging, b, c, b) for name in pair)


def test_overlap_is_negative_touching_zero():
    square = np.array([[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]])
    assert separation(square, square + (2.0, 0.0))[0] == pytest.approx(1.0)
    assert separation(square, square + (1.0, 0.0))[0] == pytest.approx(0.0)
    assert separation(square, square + (0.75, 0.0))[0] == pytest.approx(-0.25)


def test_pad_pairs_follow_the_checks():
    config = load()
    assert ("distal_pad", "proximal_pad") in checked_pairs(config.packaging)
    assert ("distal_pad", "mcp_servo") in checked_pairs(config.packaging)
    off = load("goal.collision.check.proximal_pad_and_distal_pad=false",
               "goal.collision.check.mcp_servo_and_proximal_pad=false")
    pairs = checked_pairs(off.packaging)
    assert ("distal_pad", "proximal_pad") not in pairs and ("mcp_servo", "proximal_pad") not in pairs
    assert ("distal_pad", "mcp_servo") in pairs  # always checked
    assert off.packaging.proximal_pad_start_mm == 0.0


def test_the_pins_of_the_two_phalanges_and_b_prime_against_the_servo_are_checked_by_default():
    # The prototype's defaults (2026-11-19); the tests' own PINNED leaves them as written.

    from core.morphology.mechanism.linkage.packaging import layout

    def pairs(config):
        return {pair.key for pair in layout(config.packaging).pairs}

    values = read_config_file(CONFIG)
    values.pop("mechanism")
    on = pairs(MECHANISM.config_from_mapping(MECHANISM.split_settings(values)[0]))
    assert ("a_pin", "b_pin") in on and ("bp_pin", "pip_servo") in on
    off = pairs(load("goal.collision.check.a_pin_and_b_pin=false", "goal.collision.check.b_prime_pin_and_pip_servo=false"))
    assert ("a_pin", "b_pin") not in off and ("bp_pin", "pip_servo") not in off


def test_a_design_is_evaluated_with_the_objective():
    config = load("goal.pads.proximal.length_mm=[15, null]", "goal.pads.distal.length_mm=[20, null]")
    e = MECHANISM.evaluate(TRIMMED, config)
    assert e.feasible
    # The coverage at each pose of Q_eval = {90, 120, 150}: two pads' common length over L_f(q).
    assert [round(math.degrees(pose.q_rad)) for pose in e.poses] == [90, 120, 150]
    spans = pad_spans(e.finger, config.packaging)
    shorter = min(spans["proximal_pad"].length_mm, spans["distal_pad"].length_mm)
    for pose in e.poses:
        assert 0.0 <= pose.common_mm <= shorter + 1e-9
        assert pose.c_pad == pytest.approx(2.0 * pose.common_mm / pose.finger_length_mm)
    assert e.c_pad_mean == pytest.approx(sum(pose.c_pad for pose in e.poses) / 3.0)
    # The least lengths hold on the pads.
    short = MECHANISM.evaluate(TRIMMED, load("goal.pads.proximal.length_mm=[60, null]"))
    assert short.constraints["bounds_proximal_pad_mm"] > 0.0 and not short.feasible
    assert MECHANISM.objective_values(e, config.objectives) == pytest.approx((-e.c_pad_mean, -e.ma_wc))
    report = MECHANISM.report(e)
    assert report["c_pad_mean"] == e.c_pad_mean and report["q_req_deg"] == pytest.approx(150.0)


def test_the_transmission_range_bounds_the_motion():
    wide = MECHANISM.evaluate(X, load())
    narrow = MECHANISM.evaluate(X, load("goal.transmission.angle_deg=[70, 110]"))
    assert narrow.q_max_rad < wide.q_max_rad
    assert narrow.constraints["gamma_range_deg"] > 0.0 and not narrow.feasible


def test_ma_min_may_be_set():
    pads = ("goal.pads.proximal.length_mm=[15, null]", "goal.pads.distal.length_mm=[20, null]")
    assert load(*pads).ma_min == pytest.approx(0.2)  # the goal's default
    free = MECHANISM.evaluate(TRIMMED, load(*pads, "goal.transmission.ma_min=null"))
    assert free.feasible and free.constraints["ma_min"] == 0.0
    ma = free.ma_wc
    assert 0.0 < ma < 2.0
    for limit, feasible in ((ma - 0.01, True), (ma + 0.01, False)):
        e = MECHANISM.evaluate(TRIMMED, load(*pads, f"goal.transmission.ma_min={limit}"))
        assert e.constraints["ma_min"] == pytest.approx(limit - ma)
        assert e.feasible is feasible


def test_the_pip_servo_may_come_down_to_the_pad_but_not_into_it():
    config = load()
    assert MECHANISM.evaluate(X, config).constraints["static_pip_servo_pad_mm"] <= 0.0
    low = list(X)
    low[VARIABLE_NAMES.index("ap_z_mm")] = 0.0  # the servo's shaft disk reaches past the pad's top face
    assert MECHANISM.evaluate(low, config).constraints["static_pip_servo_pad_mm"] > 0.0


def test_packaging_defaults_use_signed_overlap_without_changing_pair_selection():
    packaging = LinkagePackaging()
    assert packaging.interface_offset_mm("proximal_pad") == packaging.interface_offset_mm("distal_pad") == 0.0
    assert packaging.pip_servo_above_oa and not packaging.pip_servo_pad_check
    assert packaging.overlap_depth
    assert all(packaging.pivot_radius_mm(p) == packaging.pin_radius_mm for p in ("a", "ap", "b", "bp"))


def test_the_motion_is_sampled_on_a_uniform_flexion_grid(monkeypatch):
    import importlib

    module = importlib.import_module("core.morphology.mechanism.linkage.motion")
    real, calls = module.poses, []

    def recording(linkage, b, c, bp, mcp=(0.0,)):
        calls.append((np.array(b), tuple(mcp)))
        return real(linkage, b, c, bp, mcp)

    monkeypatch.setattr(module, "poses", recording)
    config = load()
    evaluation = MECHANISM.evaluate(X, config)
    linkage = decode(X, config.link_length_resolution_mm)
    swept, mcp = calls[0]  # the coarse sweep (later calls resample between its samples)
    # From extension (no hyperextension), the MCP held at 0.
    assert swept[0] == pytest.approx((linkage.joint.b.x_mm, linkage.joint.b.z_mm)) and mcp == (0.0,)
    q = linkage.sweep_pip(np.arange(len(swept)) * config.flexion_step_rad).q_pip_rad
    assert np.diff(q) == pytest.approx(np.full(len(q) - 1, config.flexion_step_rad))
    assert evaluation.constraints["f_motion_deg"] >= 0.0


def test_a_four_bar_that_stops_closing_between_samples_collides_there():
    # Checked between samples, this design's four-bar closes at none of the
    # fine angles of a suspect step: the step is a collision, not an error.
    x = (19.6, 19.8, 0.0, 49.4, 14.5, -4.7, -22.9, 15.0, 78.0, 0.0, -3.8, -73.2, 9.8, 5.8)
    config = load_yaml(MECHANISM, CONFIG, ())[0]
    assert config.verify_step_rad is not None
    e = MECHANISM.evaluate(x, config)
    assert e is not None and not e.feasible


def test_runs_record_the_mechanism_and_reload(tmp_path):
    import json

    from core.optimization.optimizer import OptimizerSettings
    from core.optimization.study import Candidate, StudyResult, load_run, save_result

    config = load()
    candidate = Candidate(X, MECHANISM.evaluate(X, config))
    run = save_result(StudyResult(MECHANISM, config, OptimizerSettings(), (candidate,), 1), tmp_path / "run")
    loaded = load_run(run)
    assert loaded.mechanism is MECHANISM and loaded.current
    assert loaded.objectives == config.objectives
    assert loaded.config == config
    reloaded = MECHANISM.evaluate(X, loaded.config)
    assert reloaded.c_pad_mean == candidate.evaluation.c_pad_mean
    # Runs recorded as linkage_v3 (before the rename) load as this mechanism.
    metadata = json.loads((run / "run.json").read_text())
    metadata["mechanism"] = "linkage_v3"
    (run / "run.json").write_text(json.dumps(metadata))
    assert load_run(run).mechanism is MECHANISM


def test_the_search_coordinates_keep_the_simple_constraints():
    from core.optimization.linkage import search
    from core.optimization.study import MechanismProblem

    config = load()
    problem = MechanismProblem(MECHANISM, config)
    assert problem.n_var == len(search.SEARCH_NAMES)
    rng = np.random.default_rng(0)
    designs = 0
    for _ in range(300):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        designs += 1
        d = dict(zip(VARIABLE_NAMES, x))
        assert 0.0 < d["a_x_mm"] < d["b_x_mm"]
        assert 90.0 - 0.1 <= d["b_x_mm"] + d["bc_length_mm"] <= 110.0 + 0.1
        assert d["ap_x_mm"] >= search.least_ap_x(config, d["ap_z_mm"], d["servo_tilt_deg"]) - 0.1
        assert all(abs(v * 10 - round(v * 10)) < 1e-6 for v in d.values() if v == v)  # on the 0.1 mm grid (NaN: the packaging's drop)
        # Each pad ends off its own joint's pin (A, B: 3 mm) unless hung below it.
        finger = decode(x)  # (unrounded: a design whose bars do not close is the evaluation's to reject)
        proximal_most, distal_least = search._clear_of_pins(config, d["a_x_mm"], d["a_z_mm"], d["b_x_mm"],
                                                            finger.pad_offsets_mm)
        assert finger.proximal_end.x_mm <= proximal_most + 0.11
        assert finger.distal_start.x_mm >= distal_least - 0.11
        if min(finger.pad_offsets_mm) < 3.0:  # on or near the line: short of the pin's housing
            assert min(proximal_most - d["a_x_mm"], d["b_x_mm"] - distal_least) < 0.0
    # (A short A leaves no room for the proximal pad clear of A's pin: no design there.)
    assert designs > 60
    # A design maps to coordinates and back.
    assert problem.to_mm(problem.to_steps(X))[:len(X)] == pytest.approx(X, abs=0.11)  # (then the drops: NaN)


def test_older_studies_are_searched_in_the_design_vector():
    config = dataclasses.replace(load(), relative_bounds=None)
    assert MECHANISM.search_names(config) == VARIABLE_NAMES
    assert MECHANISM.to_design(X, config) == X


def test_a_may_be_kept_out_of_the_pip_servo_body():
    # A' 8 mm over A: A's housing (3 mm) lies inside the servo's rounded
    # front (9.5 mm), allowed only with the check off.
    x = list(X)
    x[VARIABLE_NAMES.index("ap_z_mm")] = 8.0
    assert MECHANISM.evaluate(x, load()).constraints["static_pivot_pin_mm"] <= 0.0
    checked = MECHANISM.evaluate(x, load("goal.collision.check.a_pin_and_pip_servo=true"))
    assert not checked.feasible
    # A's centre is inside the body (its distance 0): the violation is its whole radius.
    assert checked.constraints["static_pivot_pin_mm"] == pytest.approx(3.0)


def test_the_pads_may_be_kept_off_their_own_pins():
    off = load("goal.pads.proximal.length_mm=[20, null]", "goal.pads.distal.length_mm=[20, null]")
    names = list(VARIABLE_NAMES)
    # X's pads, on their link lines, end short of A and start past B: clear of them.
    e = MECHANISM.evaluate(X, off)
    assert e.constraints["bounds_proximal_pad_mm"] <= 0.0 and e.constraints["bounds_distal_pad_mm"] <= 0.0
    # Run under its pin on the line, a pad meets the housing: it does not fit
    # (the pad is not moved down to clear it).
    # The housing's whole radius (3 mm) inside the pad's block: the violation.
    x = list(X)
    x[names.index("app_offset_mm")] += 5.0  # A'' 2 mm past A
    assert MECHANISM.evaluate(x, off).constraints["bounds_proximal_pad_mm"] == pytest.approx(3.0)
    x = list(X)
    x[names.index("bpp_offset_mm")] += 5.0  # B'' 2 mm behind B
    assert MECHANISM.evaluate(x, off).constraints["bounds_distal_pad_mm"] == pytest.approx(3.0)


def test_a_symmetric_four_bar_sets_b_prime():
    from core.optimization.linkage import search
    from core.optimization.study import MechanismProblem

    config = load("goal.link.symmetric_four_bar=true")
    assert not set(search.SYMMETRIC_DROPPED) & set(MECHANISM.search_names(config))
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(1)
    found = 0
    for _ in range(300):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        d = dict(zip(VARIABLE_NAMES, x))
        a, ap = np.array((d["a_x_mm"], d["a_z_mm"])), np.array((d["ap_x_mm"], d["ap_z_mm"]))
        b, bp = np.array((d["b_x_mm"], d["b_z_mm"])), np.array((d["bp_x_mm"], d["bp_z_mm"]))
        # Opposite sides equal (to the grid), and crossed: not the parallelogram
        # (the two coincide only with A, A' and B in line).
        assert np.linalg.norm(bp - b) == pytest.approx(np.linalg.norm(ap - a), abs=0.15)
        assert np.linalg.norm(bp - a) == pytest.approx(np.linalg.norm(b - ap), abs=0.15)
        area = abs((ap - a)[0] * (b - a)[1] - (ap - a)[1] * (b - a)[0]) / 2.0
        assert area < 20.0 or np.linalg.norm(bp - (b + a - ap)) > 0.5
        found += 1
    assert found > 50


@pytest.mark.parametrize("extension", [0.0, 5.0])
def test_a_pad_extension_holds_the_inner_ends_past_the_pin_housings(extension):
    from core.optimization.study import MechanismProblem

    config = load(f"goal.pads.extension_mm={extension}")
    assert not {"app_offset_mm", "bpp_offset_mm"} & set(MECHANISM.search_names(config))
    radius = config.packaging.pivot_radius_mm
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(2)
    found = 0
    for _ in range(200):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        d = dict(zip(VARIABLE_NAMES, x))
        assert d["ap_x_mm"] + d["app_offset_mm"] == pytest.approx(d["a_x_mm"] + radius("a") + extension, abs=0.15)
        assert d["bp_x_mm"] - d["bpp_offset_mm"] == pytest.approx(d["b_x_mm"] - radius("b") - extension, abs=0.15)
        found += 1
    assert found > 50


def test_a_pad_extension_range_searches_each_inner_end_within_it():
    from core.optimization.linkage.search import from_design
    from core.optimization.study import MechanismProblem

    config = load("goal.pads.extension_mm=[0, 12]")
    assert {"app_share", "bpp_share"} <= set(MECHANISM.search_names(config))
    radius = config.packaging.pivot_radius_mm
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(3)
    seen = []
    for _ in range(200):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        d = dict(zip(VARIABLE_NAMES, x))
        e_a = d["ap_x_mm"] + d["app_offset_mm"] - d["a_x_mm"] - radius("a")
        e_b = d["b_x_mm"] - radius("b") - (d["bp_x_mm"] - d["bpp_offset_mm"])
        assert -0.15 <= e_a <= 12.15 and -0.15 <= e_b <= 12.15
        seen.append((e_a, e_b))
        back = dict(zip(MECHANISM.search_names(config), from_design(x, config)))
        assert 0.0 <= back["app_share"] <= 1.0 and 0.0 <= back["bpp_share"] <= 1.0
    assert len(seen) > 50
    spread = np.ptp(np.array(seen), axis=0)
    assert (spread > 6.0).all()  # each end on its own over the range
    with pytest.raises(ValueError, match="extension_mm"):
        load("goal.pads.extension_mm=[5, 2]")


def test_many_arcs_match_one_arc_each():
    from core.morphology.mechanism.linkage.motion import arc_points, arc_points_many

    rng = np.random.default_rng(5)
    starts, ends = rng.uniform(-30, 30, (6, 2)), rng.uniform(-30, 30, (6, 2))
    for sagitta in (0.0, 3.0, -5.0):
        many = arc_points_many(starts, ends, sagitta)
        for k in range(len(starts)):
            one = arc_points(starts[k], ends[k], sagitta)
            assert np.allclose(many[k][[0, -1]], one[[0, -1]])
            if sagitta:
                assert np.allclose(many[k], one)


def test_the_bar_a_bp_bows_away_from_the_servo_when_it_shares_its_layer():
    from core.morphology.mechanism.linkage.motion import driver_link_servo_clearance_mm, sagitta_grid
    from core.morphology.packaging.shapes import ServoFootprint

    servo = ServoFootprint(pivot=(10.0, 8.0), rear=(-1.0, 0.0), radius_mm=6.0, rear_extent_mm=30.0)
    a, bp = np.array((0.0, 0.0)), np.array([[20.0, 0.0]])  # the chord passes 2 mm under the body
    gaps = driver_link_servo_clearance_mm(a, bp, servo, 2.0, sagitta_grid(3.0))
    assert gaps[0.0] == pytest.approx(1.0)
    # bowed toward the body (left of A -> B', +z) it hits it; away, no less clear (its ends stay under it)
    assert gaps[3.0] < 0.0 < gaps[0.0] <= gaps[-3.0] + 1e-9
    assert sagitta_grid(2.0) == (0.0, -1.0, 1.0, -2.0, 2.0)


def test_with_the_servo_check_a_design_records_its_bows_and_clearance():
    config = load("goal.collision.check.a_b_prime_bar_and_pip_servo=true", "goal.loss.linkage_occlusion_width_mm=6",
                  "goal.loss.linkage_bar_sagitta_max_mm=5")
    assert config.packaging.driver_link_servo_check
    e = MECHANISM.evaluate(X, config)
    assert "motion_driver_link_servo_mm" in e.constraints
    if e.constraints["motion_driver_link_servo_mm"] == 0.0 and not math.isnan(e.driver_link_servo_mm):
        assert e.driver_link_servo_mm >= -0.01
    assert all(abs(v) <= 5.0 for v in e.bar_sagittas_mm)
    plain = MECHANISM.evaluate(X, load())
    assert math.isnan(plain.driver_link_servo_mm) and plain.constraints["motion_driver_link_servo_mm"] == 0.0


@pytest.mark.parametrize("value", ["-1", "true"])
def test_a_pad_extension_is_a_length_of_0_or_more(value):
    with pytest.raises(ValueError, match="extension_mm"):
        load(f"goal.pads.extension_mm={value}")


def test_wide_bars_hide_at_least_what_their_lines_hide():
    from core.geometry.intervals import face_occluded_set
    from core.morphology.mechanism.linkage.motion import bar_occluders

    face, normal = np.array(((0.0, 0.0), (40.0, 0.0))), np.array((0.0, -1.0))
    bars = [(np.array((20.0, -10.0)), np.array((20.0, -30.0)))]  # in front of the face, across it
    hidden = {w: face_occluded_set(face, normal, **bar_occluders(bars, w)).measure for w in (0.0, 6.0)}
    assert hidden[0.0] == pytest.approx(0.0, abs=1e-9)  # a line along the normal hides a point
    assert hidden[6.0] == pytest.approx(6.0, abs=1e-6)  # the bar's width
    config = load("goal.loss.include_linkage_occlusion=true")
    wide = load("goal.loss.include_linkage_occlusion=true", "goal.loss.linkage_occlusion_width_mm=6")
    line, thick = (MECHANISM.report(MECHANISM.evaluate(X, c))["c_pad_mean"] for c in (config, wide))
    assert thick <= line + 1e-12
    with pytest.raises(ValueError, match="linkage_occlusion_width_mm"):
        load("goal.loss.linkage_occlusion_width_mm=-1")


def test_a_curved_bar_bows_by_its_sagitta_and_hides_no_more_than_a_straight_one():
    from core.morphology.mechanism.linkage.motion import arc_points

    start, end = np.array((0.0, 0.0)), np.array((20.0, 0.0))
    for sagitta in (3.0, -5.0):
        points = arc_points(start, end, sagitta, segments=8)
        assert points[0] == pytest.approx(start) and points[-1] == pytest.approx(end)
        assert points[4] == pytest.approx((10.0, sagitta))  # the middle, to the left of start -> end when positive
        radius = (100.0 + sagitta ** 2) / (2.0 * abs(sagitta))
        centre = np.array((10.0, sagitta - math.copysign(radius, sagitta)))
        assert np.linalg.norm(points - centre, axis=1) == pytest.approx(np.full(9, radius))  # one circle
    straight = load("goal.loss.include_linkage_occlusion=true", "goal.loss.linkage_occlusion_width_mm=6")
    curved = load("goal.loss.include_linkage_occlusion=true", "goal.loss.linkage_occlusion_width_mm=6",
                  "goal.loss.linkage_bar_sagitta_max_mm=5")
    values = [MECHANISM.report(MECHANISM.evaluate(X, c))["c_pad_mean"] for c in (straight, curved)]
    assert values[1] >= values[0] - 1e-12


def test_the_proximal_pad_may_stop_at_the_fold():
    from core.morphology.mechanism.linkage.measures import extended_icr_x

    d = dict(zip(VARIABLE_NAMES, X))
    icr_x = extended_icr_x((d["a_x_mm"], 0.0), (d["ap_x_mm"], d["ap_z_mm"]), (d["b_x_mm"], 0.0),
                           (d["bp_x_mm"], d["bp_z_mm"]))
    assert d["a_x_mm"] < icr_x < d["b_x_mm"]  # between the joints, where the bars cross
    # A limit short of A (a pad on O-A cannot pass under A anyway): A'' 1 mm past it.
    limit = d["a_x_mm"] - 5.0
    config = load(f"goal.pads.proximal.past_icr_max_mm={limit - icr_x}", "goal.pads.proximal.length_mm=[15, null]",
                  "goal.pads.distal.length_mm=[20, null]")
    names = list(VARIABLE_NAMES)
    x = list(X)
    x[names.index("app_offset_mm")] = limit + 1.0 - d["ap_x_mm"]
    assert MECHANISM.evaluate(x, config).constraints["bounds_proximal_pad_mm"] == pytest.approx(1.0, abs=0.15)
    x[names.index("app_offset_mm")] -= 2.0
    assert MECHANISM.evaluate(x, config).constraints["bounds_proximal_pad_mm"] <= 0.0


def test_the_four_bar_span_may_be_bounded():
    d = dict(zip(VARIABLE_NAMES, X))
    span = d["b_x_mm"] - d["a_x_mm"]  # A and B on the axis, extended (B within the grid)
    e = MECHANISM.evaluate(X, load(f"goal.link.joint_span_mm=[null, {span - 2.0}]"))
    assert e.constraints["bounds_proportions_mm"] == pytest.approx(2.0, abs=0.1)
    assert MECHANISM.evaluate(X, load(f"goal.link.joint_span_mm=[null, {span + 1.0}]")).constraints[
        "bounds_proportions_mm"] <= 0.0


def test_the_links_may_be_bounded_as_shares_of_the_finger():
    # The finger's segments: |OA''| and |B''C|.
    e = MECHANISM.evaluate(X, load())
    oc, proximal, distal = e.finger_length_mm, e.finger.proximal.length_mm, e.finger.distal.length_mm
    # A least share is a constraint.
    low = MECHANISM.evaluate(X, load(f"goal.link.proximal_length_ratio=[{(proximal + 2.0) / oc}, null]"))
    assert low.constraints["bounds_proportions_mm"] == pytest.approx(2.0, abs=1e-6)
    high = MECHANISM.evaluate(X, load(f"goal.link.distal_length_ratio=[null, {(distal - 3.0) / oc}]"))
    assert high.constraints["bounds_proportions_mm"] == pytest.approx(3.0, abs=1e-6)
    assert MECHANISM.evaluate(X, load("goal.link.proximal_length_ratio=[0.2, 0.5]",
                                      "goal.link.distal_length_ratio=[0.2, 0.45]")).constraints[
        "bounds_proportions_mm"] <= 0.0


def test_a_contact_module_does_not_relax_its_segments_share():
    # Every requirement holds (problem formulation A.2): a pad's least length
    # on a segment leaves that segment's least share a constraint.
    e = MECHANISM.evaluate(X, load())
    oc, proximal = e.finger_length_mm, e.finger.proximal.length_mm
    held = MECHANISM.evaluate(X, load(f"goal.link.proximal_length_ratio=[{(proximal + 2.0) / oc}, null]"))
    assert not held.feasible and held.constraints["bounds_proportions_mm"] == pytest.approx(2.0, abs=1e-6)


def test_the_four_bar_span_may_be_bounded_as_a_share():
    e = MECHANISM.evaluate(X, load())
    d = dict(zip(VARIABLE_NAMES, X))
    span = d["b_x_mm"] - d["a_x_mm"]
    over = MECHANISM.evaluate(X, load(f"goal.link.joint_span_ratio=[null, {(span - 2.0) / e.finger_length_mm}]"))
    assert over.constraints["bounds_proportions_mm"] == pytest.approx(2.0, abs=0.1)


def test_the_pads_may_be_searched_on_their_links():
    from core.optimization.study import MechanismProblem

    config = load("goal.pads.on_links=true")
    assert not {"app_share", "bpp_share", "app_offset_mm", "bpp_offset_mm"} & set(MECHANISM.search_names(config))
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(2)
    for _ in range(100):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        try:
            linkage = decode(x, config.link_length_resolution_mm)
        except ValueError:  # the rounded bars do not close: no design
            continue
        # The proximal segment to A, the distal from B (to the grid).
        assert linkage.proximal_end.x_mm == pytest.approx(linkage.joint.a.x_mm, abs=0.1)
        assert linkage.distal_start.x_mm == pytest.approx(linkage.joint.b.x_mm, abs=0.1)  # B re-assembled, B' with it


def test_the_objective_is_the_cylinder_rule_at_each_evaluation_pose():
    from core.evaluation import common_length_mm, posed_finger_length_mm
    from core.geometry.intervals import face_occluded_set
    from core.morphology.mechanism.linkage.packaging import contact_faces

    config = load()
    assert config.include_linkage_occlusion  # the prototype profile: the crossing bars hide the faces
    e = MECHANISM.evaluate(X, config)
    linkage = decode(X, config.link_length_resolution_mm)
    a = np.array((linkage.joint.a.x_mm, linkage.joint.a.z_mm))
    ap = np.array((linkage.joint.ap.x_mm, linkage.joint.ap.z_mm))
    for pose in e.poses:
        sweep = linkage.sweep_pip([pose.q_rad])
        b, bp, tip = sweep.b[0], sweep.bp[0], sweep.tip[0]
        proximal, proximal_normal, distal, distal_normal = contact_faces(linkage, config.packaging, b, tip)
        bars = [(a, bp), (ap, b)]
        hidden = (face_occluded_set(proximal, proximal_normal, segments=bars),
                  face_occluded_set(distal[0], distal_normal[0], segments=bars))
        assert pose.common_mm == pytest.approx(common_length_mm(proximal, distal[0], hidden))
        # Each structure reaches its pad's inner end and holds its own pivot's housing.
        radius = config.packaging.pivot_radius_mm
        l1 = max(linkage.proximal.end_mm, linkage.joint.a.x_mm + radius("a"))
        from_b = min(linkage.distal.start_mm, -radius("b"))
        start = b + from_b * (tip - b) / linkage.distal.end_mm
        l2 = linkage.distal.end_mm - from_b
        assert pose.finger_length_mm == pytest.approx(posed_finger_length_mm(l1, l2, (l1, 0.0), start))
    # Extended, the gap between the structures is no longer than |AB| less the housings.
    joint = linkage.joint
    assert l1 + l2 <= e.finger_length_mm and \
        e.finger_length_mm - l1 - l2 <= joint.b.x_mm - joint.a.x_mm - radius("a") - radius("b") + 1e-3


def test_every_pad_mounts_on_its_link_line_whatever_it_meets():
    from core.morphology.mechanism.linkage.packaging import pad_offsets

    config = load()
    names = list(VARIABLE_NAMES)
    within = decode(X, config.link_length_resolution_mm)
    under = list(X)
    under[names.index("app_offset_mm")] += 5.0  # the proximal pad 2 mm past A, under its pin
    under_a = decode(under, config.link_length_resolution_mm)
    # One datum: no offset, short of A or under it (the pin a collision, not a reason to move the pad).
    for finger in (within, under_a):
        assert pad_offsets(finger, config.packaging) == {"proximal_pad": 0.0, "distal_pad": 0.0}
    assert MECHANISM.evaluate(X, config).feasible
    assert not MECHANISM.evaluate(under, config).feasible

def test_the_search_does_not_bound_a_by_the_segment_ratio():
    from core.optimization.study import MechanismProblem

    # The ratio bounds |OA''| (A'' set by the pad's end, after A): A itself may
    # lie short of the share, as the evaluation allows, with the pad past it.
    config = load("goal.link.proximal_length_ratio=[0.35, null]")
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(0)
    short = 0
    for _ in range(300):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        d = dict(zip(VARIABLE_NAMES, x))
        length = math.hypot(d["b_x_mm"] + d["bc_length_mm"], d["b_z_mm"])
        short += d["a_x_mm"] < 0.35 * length - 1.0
    assert short > 0


def test_a_fixed_layout_keeps_its_mounting_when_its_modules_change():
    from core.morphology.mechanism.linkage.packaging import proximal_pad_polygon
    from core.optimization.analysis.tradeoff import Modules, with_modules

    config = load()
    linkage = decode(X, config.link_length_resolution_mm)
    # Shorter or thicker modules: the same mounting surface on O-A, the thickness palmar of it.
    for modules in (Modules(10.0, 5.0, 20.0, 5.0), Modules(25.0, 8.0, 25.0, 8.0)):
        pad = proximal_pad_polygon(linkage, with_modules(config, modules).packaging)
        assert pad[:, 1].max() == pytest.approx(0.0)
        assert pad[:, 1].min() == pytest.approx(-modules.proximal_height_mm)

def test_the_mounting_offset_is_a_design_variable_below_the_one_datum():
    from core.morphology.mechanism.linkage.packaging import pad_offsets, proximal_pad_polygon
    from core.optimization.analysis.tradeoff import Modules, with_modules

    config = load()
    names = list(VARIABLE_NAMES)
    assert config.bounds["proximal_mount_offset_mm"] == config.bounds["distal_mount_offset_mm"] == (0.0, 10.0)
    base = (*X, 0.0, 0.0)  # X on the link lines
    # The mounting surface d below O-A, the face d + h: the face's depth reported.
    hung = list(base)
    hung[names.index("proximal_mount_offset_mm")] = 4.0
    finger = decode(hung, config.link_length_resolution_mm)
    pad = proximal_pad_polygon(finger, config.packaging)
    assert pad[:, 1].max() == pytest.approx(-4.0) and pad[:, 1].min() == pytest.approx(-9.0)
    assert MECHANISM.evaluate(hung, config).proximal_depth_mm == pytest.approx(9.0)
    # Run under A (2 mm past it): on the line it meets A's housing; hung below
    # the housing (3 mm), it clears it. The offset is chosen, never set to clear.
    under = list(base)
    under[names.index("app_offset_mm")] += 5.0
    assert MECHANISM.evaluate(under, config).constraints["bounds_proximal_pad_mm"] == pytest.approx(3.0)
    under[names.index("proximal_mount_offset_mm")] = 3.5
    assert MECHANISM.evaluate(under, config).constraints["bounds_proximal_pad_mm"] <= 0.0
    # A fixed layout keeps its offset whatever the module.
    for modules in (Modules(10.0, 5.0, 20.0, 5.0), Modules(25.0, 8.0, 25.0, 8.0)):
        held = proximal_pad_polygon(finger, with_modules(config, modules).packaging)
        assert held[:, 1].max() == pytest.approx(-4.0)
        assert held[:, 1].min() == pytest.approx(-4.0 - modules.proximal_height_mm)
        assert pad_offsets(finger, with_modules(config, modules).packaging)["proximal_pad"] == 4.0
    # Held at a number, it is not searched ([0, 0]: on the line, the link-line formulation).
    on_line = load("goal.pads.proximal.mount_offset_mm=0", "goal.pads.distal.mount_offset_mm=0")
    assert on_line.bounds["proximal_mount_offset_mm"] == (0.0, 0.0)


def test_aligned_mounting_offsets_search_one_offset_for_both_pads():
    from core.optimization.linkage.search import from_design, search_box, search_names, to_design

    free = load()
    assert "distal_mount_offset_mm" in search_names(free)
    aligned = load("goal.alignment.contact_faces=true", "goal.pads.proximal.mount_offset_mm=[0,6]",
                   "goal.pads.distal.mount_offset_mm=[2,10]")
    assert aligned.align_contact_faces
    # One offset, on the overlap of the two ranges.
    assert aligned.bounds["proximal_mount_offset_mm"] == aligned.bounds["distal_mount_offset_mm"] == (2.0, 6.0)
    names = search_names(aligned)
    assert "distal_mount_offset_mm" not in names
    low, high = search_box(aligned)
    rng = np.random.default_rng(0)
    decoded = 0
    for _ in range(300):
        design = to_design(rng.uniform(low, high), aligned)
        if design is None:
            continue
        decoded += 1
        d = dict(zip(VARIABLE_NAMES, design))
        assert d["proximal_mount_offset_mm"] == d["distal_mount_offset_mm"]
        assert 2.0 <= d["proximal_mount_offset_mm"] <= 6.0
        assert len(from_design(design, aligned)) == len(names)
    assert decoded > 0
    # Ranges with no offset in common cannot be aligned: a warning, not an error.
    apart = load("goal.alignment.contact_faces=true", "goal.pads.proximal.mount_offset_mm=[0,1]",
                 "goal.pads.distal.mount_offset_mm=[2,10]")
    assert "no mounting offsets" in apart.alignment_warning()
    # Nor heights the offsets cannot take up (proximal 8 mm, distal 3 mm, both in [0, 2]).
    tall = load("goal.alignment.contact_faces=true", "goal.pads.proximal.height_mm=8",
                "goal.pads.distal.height_mm=3", "goal.pads.proximal.mount_offset_mm=[0,2]",
                "goal.pads.distal.mount_offset_mm=[0,2]")
    assert "differ by 5.0 mm" in tall.alignment_warning()
    # Unaligned, the same pads are no concern.
    assert load("goal.alignment.contact_faces=false", "goal.pads.proximal.height_mm=8",
                "goal.pads.distal.height_mm=3", "goal.pads.proximal.mount_offset_mm=[0,2]",
                "goal.pads.distal.mount_offset_mm=[0,2]").alignment_warning() is None


def test_aligned_pads_of_different_heights_put_their_faces_at_one_depth():
    from core.optimization.linkage.search import search_box, to_design
    from core.optimization.mounting import _aligned

    # A proximal pad 3 mm thicker mounts 3 mm shallower: offset + height equal.
    aligned = load("goal.alignment.contact_faces=true", "goal.pads.proximal.height_mm=8",
                   "goal.pads.distal.height_mm=5", "goal.pads.proximal.mount_offset_mm=[0,6]",
                   "goal.pads.distal.mount_offset_mm=[2,10]")
    assert aligned.bounds["proximal_mount_offset_mm"] == (0.0, 6.0)
    assert aligned.bounds["distal_mount_offset_mm"] == (3.0, 9.0)
    low, high = search_box(aligned)
    rng = np.random.default_rng(0)
    decoded = 0
    for _ in range(300):
        design = to_design(rng.uniform(low, high), aligned)
        if design is None:
            continue
        decoded += 1
        d = dict(zip(VARIABLE_NAMES, design))
        assert d["proximal_mount_offset_mm"] + 8.0 == pytest.approx(d["distal_mount_offset_mm"] + 5.0)
    assert decoded > 0
    # The least depths 1 (proximal) and 2 (distal) give faces 9 and 7 deep: both at 9.
    assert _aligned((1.0, 2.0), aligned.packaging) == pytest.approx((1.0, 4.0))


def test_the_alignments_are_read_from_one_table():
    config = load()
    assert config.align_joint_axes and config.bounds["a_z_mm"] == config.bounds["b_z_mm"] == (0.0, 0.0)
    with pytest.raises(ValueError, match="moved to goal.alignment.contact_faces"):
        load("goal.pads.align_mount_offsets=true")
    with pytest.raises(ValueError, match="joint_axes puts it at 0"):
        load("solver.search_bounds.a_z_mm=[0, 5]")
    free = load("goal.alignment.joint_axes=false", "solver.search_bounds.a_z_mm=[0, 5]",
                "solver.search_bounds.b_z_mm=[0, 0]")
    assert not free.align_joint_axes and free.bounds["a_z_mm"] == (0.0, 5.0)


def test_both_alignments_warn_when_the_least_pads_cannot_share_the_line(tmp_path, capsys):
    import importlib.util

    fits = load("goal.alignment.contact_faces=true")
    assert fits.alignment_warning() is None
    crowded = load("goal.alignment.contact_faces=true", "goal.pads.proximal.length_mm=[60, null]",
                   "goal.pads.distal.length_mm=[60, null]")
    assert "no design" in crowded.alignment_warning()
    assert load("goal.pads.proximal.length_mm=[60, null]", "goal.pads.distal.length_mm=[60, null]",
                "goal.alignment.contact_faces=false").alignment_warning() is None
    # The run stops before it starts.
    path = tmp_path / "crowded.yaml"
    path.write_text(f"base: {CONFIG}\nmechanism: linkage\noutput: {tmp_path / 'runs'}\n"
                    "goal:\n  link:\n    finger_length_mm: [90, 110]\n  alignment:\n    contact_faces: true\n"
                    "  pads:\n    proximal:\n      length_mm: [60, null]\n    distal:\n      length_mm: [60, null]\n")
    spec = importlib.util.spec_from_file_location("run_script", CONFIG.parents[1] / "run.py")
    run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(run)
    assert run.main([str(path)]) == 1
    assert "warning: goal.alignment" in capsys.readouterr().err
    assert not (tmp_path / "runs").exists()


def test_runs_recorded_with_aligned_mounting_offsets_load_as_aligned_contact_facess():
    from core.optimization.linkage.record import config_from_json, config_to_json

    recorded = config_to_json(load("goal.alignment.contact_faces=true"))
    recorded["align_mount_offsets"] = recorded.pop("align_contact_faces")
    assert config_from_json(recorded).align_contact_faces


def test_a_pads_inner_end_may_be_held_near_its_pivot():
    # |B''_x - B_x| (and |A''_x - A_x|), extended: absent, no limit.
    e = MECHANISM.evaluate(X, load())
    gap = abs(e.finger.distal_start.x_mm - e.finger.joint.b.x_mm)
    assert gap > 2.0 and e.constraints["bounds_distal_pad_mm"] <= 0.0
    held = MECHANISM.evaluate(X, load(f"goal.pads.distal.pivot_gap_max_mm={gap - 2.0}"))
    assert held.constraints["bounds_distal_pad_mm"] == pytest.approx(2.0, abs=1e-6) and not held.feasible
    assert MECHANISM.evaluate(X, load(f"goal.pads.distal.pivot_gap_max_mm={gap + 1.0}")).constraints[
        "bounds_distal_pad_mm"] <= 0.0


def test_the_pivots_may_be_bounded_as_shares_of_the_finger():
    # |OA| and |BC| (the four-bar's pivots) over the extended |OC|.
    e = MECHANISM.evaluate(X, load())
    oc = e.finger_length_mm
    oa, bc = e.finger.joint.a.x_mm, e.finger.joint.b.distance_to(e.finger.tip)
    assert bc == pytest.approx(X[VARIABLE_NAMES.index("bc_length_mm")], abs=0.06)
    short_a = MECHANISM.evaluate(X, load(f"goal.link.oa_ratio=[{(oa + 2.0) / oc}, null]"))
    assert short_a.constraints["bounds_proportions_mm"] == pytest.approx(2.0, abs=1e-6)
    short_c = MECHANISM.evaluate(X, load(f"goal.link.bc_ratio=[{(bc + 3.0) / oc}, null]"))
    assert short_c.constraints["bounds_proportions_mm"] == pytest.approx(3.0, abs=1e-6)
    assert MECHANISM.evaluate(X, load(f"goal.link.oa_ratio=[{(oa - 1.0) / oc}, null]",
                                      f"goal.link.bc_ratio=[{(bc - 1.0) / oc}, null]")).constraints[
        "bounds_proportions_mm"] <= 0.0


def test_the_pip_servo_may_be_kept_near_the_mcp_servo():
    from core.morphology.mechanism.linkage.packaging import assembly, least_margin_mm, reference_poses

    config = load()
    e = MECHANISM.evaluate(X, config)
    gap = least_margin_mm(assembly(e.finger, config.packaging), reference_poses(e.finger), config.packaging,
                          ("mcp_servo", "pip_servo"))
    assert gap > 1.0 and e.constraints["static_mcp_servo_mm"] == pytest.approx(-gap)
    near = MECHANISM.evaluate(X, load(f"goal.hardware.pip_servo.mcp_gap_max_mm={gap - 1.0}"))
    assert near.constraints["static_mcp_servo_mm"] == pytest.approx(1.0, abs=1e-6) and not near.feasible


def test_pads_may_be_held_to_extend_past_their_pivots():
    from core.optimization.linkage.search import search_box, to_design

    # X's proximal pad ends short of A: a violation of that much.
    e = MECHANISM.evaluate(X, load())
    short = e.finger.joint.a.x_mm - e.finger.proximal_end.x_mm
    assert short > 0.0
    held = MECHANISM.evaluate(X, load("goal.pads.extend_past_pivots=true"))
    assert held.constraints["bounds_proximal_pad_mm"] >= short - 1e-9 and not held.feasible
    # The search only offers pads that reach their pivots.
    config = load("goal.pads.extend_past_pivots=true", "goal.pads.proximal.mount_offset_mm=[0, 10]",
                  "goal.pads.distal.mount_offset_mm=[0, 10]")
    low, high = search_box(config)
    rng = np.random.default_rng(0)
    decoded = 0
    for _ in range(400):
        x = to_design(rng.uniform(low, high), config)
        if x is None:
            continue
        decoded += 1
        f = decode(x, config.link_length_resolution_mm)
        assert f.proximal_end.x_mm >= f.joint.a.x_mm - 1e-9 and f.distal_start.x_mm <= f.joint.b.x_mm + 1e-9
    assert decoded > 0


def test_the_idealized_cfl_has_no_pip_servo_body():
    from core.morphology.mechanism.linkage.packaging import layout
    from core.optimization.linkage.search import least_ap_x

    ideal_mechanism = mechanism("linkage_idealized")
    ideal = load_yaml(ideal_mechanism, CONFIG, PINNED)[0]
    real = load()
    assert not ideal.packaging.pip_servo_body and real.packaging.pip_servo_body
    built = layout(ideal.packaging)
    keys = {pair.key for pair in (*built.pairs, *built.kept)}
    assert not any("pip_servo" in key or "pip_shaft" in key for key in keys)
    assert ("ap_pin", "proximal_pad") in keys or any("ap_pin" in key for key in keys)  # A''s pin housing stays
    assert least_ap_x(ideal, 10.0, 15.0) == -math.inf and least_ap_x(real, 10.0, 15.0) > -math.inf
    e = ideal_mechanism.evaluate(X, ideal)
    for name in ("static_mcp_servo_mm", "static_pip_servo_pad_mm", "static_pivot_pin_mm"):
        assert e.constraints[name] <= 0.0
    # Its motion and coverage are the linkage's: no servo pair in the sweep.
    assert e.c_pad_mean >= MECHANISM.evaluate(X, real).c_pad_mean - 1e-9


def test_the_occlusion_kernel_matches_the_pure_python_union():
    from core.geometry.intervals import face_occluded_set

    rng = np.random.default_rng(11)
    for _ in range(300):
        face = rng.uniform(-20, 20, (2, 2))
        normal = rng.normal(size=2)
        normal /= np.linalg.norm(normal)
        segments = [tuple(rng.uniform(-30, 30, (2, 2))) for _ in range(rng.integers(0, 12))]
        disks = [(rng.uniform(-30, 30, 2), float(rng.uniform(0, 5))) for _ in range(rng.integers(0, 6))]
        fast = face_occluded_set(face, normal, segments=segments, disks=disks)
        slow = oracles.face_occluded_set(face, normal, segments=segments, disks=disks)
        assert len(fast.intervals) == len(slow.intervals)
        assert np.allclose(np.array(fast.intervals).reshape(-1, 2), np.array(slow.intervals).reshape(-1, 2),
                           atol=1e-12)


def test_the_bar_kernels_hide_what_the_bar_occluders_hide():
    from core.morphology.mechanism.linkage.motion import _bars_hidden, _hidden_mm, bar_occluders

    rng = np.random.default_rng(13)
    for _ in range(200):
        face = rng.uniform(-20, 20, (2, 2))
        normal = rng.normal(size=2)
        normal /= np.linalg.norm(normal)
        bars = [tuple(rng.uniform(-30, 30, (2, 2))) for _ in range(2)]
        width, sagittas = float(rng.choice([0.0, 6.0])), tuple(float(v) for v in rng.integers(-5, 6, 2))
        reference = oracles.face_occluded_set(face, normal, **_listed(
            [bar_occluders([bar], width, s) for bar, s in zip(bars, sagittas)]))
        found = _bars_hidden(face, normal, bars, width, sagittas)
        assert found.measure == pytest.approx(reference.measure, abs=1e-9)
        one = oracles.face_occluded_set(face, normal, **_listed([bar_occluders([bars[0]], width, sagittas[0])]))
        assert _hidden_mm([(((face, normal),), bars[0])], width, sagittas[0]) == pytest.approx(one.measure, abs=1e-9)


def _listed(parts):
    segments = [tuple(piece) for part in parts for piece in part["segments"]]
    disks = [(c, r) for part in parts for c, r in zip(*part["disks"])]
    return {"segments": segments, "disks": disks}


def test_the_arc_servo_kernel_matches_the_arcs_piece_by_piece():
    from core.morphology.mechanism.linkage.motion import ARC_SEGMENTS, arc_points_many
    from core.morphology.packaging.shapes import ServoFootprint

    rng = np.random.default_rng(17)
    for _ in range(40):
        servo = ServoFootprint(pivot=tuple(rng.uniform(-5, 5, 2)), rear=tuple(np.array((-1.0, 0.3)) / np.hypot(1, 0.3)),
                               radius_mm=float(rng.uniform(5, 12)), rear_extent_mm=30.0)
        a, ends = rng.uniform(-15, 15, 2), rng.uniform(-30, 30, (20, 2))
        sagittas = [-5.0, -2.0, 0.0, 3.0, 5.0]
        fast = servo.distance_to_arcs(a, ends, sagittas, ARC_SEGMENTS)
        for value, got in zip(sagittas, fast):
            points = arc_points_many(np.broadcast_to(a, ends.shape), ends, value)
            slow = servo.distance_to_segments(points[:, :-1].reshape(-1, 2), points[:, 1:].reshape(-1, 2)).min()
            assert got == pytest.approx(slow, abs=1e-9)


def test_the_pruned_arc_servo_kernel_matches_every_arc_taken():
    """The kernel skips arcs whose chord, less the sagitta, is past the least so
    far, and steps each arc by a turn (2026-12-07): the same least as every
    arc's pieces, apart or touching, box or D-shaped, and for bows past the
    half chord (the long way round, where no arc is skipped)."""

    from core.morphology.mechanism.linkage.motion import ARC_SEGMENTS, arc_points_many
    from core.morphology.packaging.shapes import ServoFootprint

    rng = np.random.default_rng(23)
    positive = 0
    for trial in range(200):
        turn = rng.uniform(0, 2 * np.pi)
        servo = ServoFootprint(pivot=tuple(rng.uniform(-3, 3, 2)), rear=(math.cos(turn), math.sin(turn)),
                               radius_mm=float(rng.uniform(3, 8)), rear_extent_mm=float(rng.uniform(5, 25)),
                               front_mm=float(rng.choice([0.0, 4.0])), cap_mm=float(rng.choice([0.0, 6.0])))
        a = rng.uniform(-40, 40, 2)
        heading = rng.uniform(0, 2 * np.pi) + rng.uniform(-1.0, 1.0, 30)
        reach = rng.uniform(2.0, 25.0) + rng.uniform(-0.5, 0.5, 30)  # a driver link: one length, as posed
        ends = a + reach[:, None] * np.stack((np.cos(heading), np.sin(heading)), axis=1)
        sagittas = [0.0, -1.0, 1.0, -3.0, 3.0, -5.0, 5.0, -12.0, 12.0]
        fast = servo.distance_to_arcs(a, ends, sagittas, ARC_SEGMENTS)
        for value, got in zip(sagittas, fast):
            points = arc_points_many(np.broadcast_to(a, ends.shape), ends, value)
            slow = servo.distance_to_segments(points[:, :-1].reshape(-1, 2), points[:, 1:].reshape(-1, 2)).min()
            assert got == pytest.approx(slow, abs=1e-9), (trial, value)
            positive += slow > 0.0
    assert positive > 300  # most apart, so the skipping is exercised


def test_the_pip_sweep_kernel_matches_the_array_form():
    """``FourBar.sweep_pip`` in one numba pass (2026-12-07) against the numpy
    arrays it replaced: every field, and where the four-bar stops closing."""

    from core.optimization.study import MechanismProblem

    config = load()
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(5)
    q = np.radians(np.arange(0.0, 180.5, 0.5))
    lengths, short = set(), 0
    for _ in range(300):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        joint = decode(x).joint
        for angles in (q, q[::-7], q[:1], q[:0], -q[:40]):
            fast, slow = joint.sweep_pip(angles), oracles.sweep_pip(joint, angles)
            for field in dataclasses.fields(slow):
                expected, got = getattr(slow, field.name), getattr(fast, field.name)
                if expected is None:
                    assert got is None
                    continue
                assert got.shape == expected.shape, field.name
                np.testing.assert_allclose(got, expected, rtol=0.0, atol=1e-9, err_msg=field.name)
        lengths.add(len(joint.sweep_pip(q).q_pip_rad))
        short += len(joint.sweep_pip(q).q_pip_rad) < len(q)
    assert short > 10 and len(lengths) > 10  # some stop closing, at many places


def test_the_servo_pad_gap_matches_the_assembly_margin():
    """``pip_servo_pad_gap_mm`` straight from the two parts (2026-12-07), as the
    assembly's margin of the pair gives it, at many pad depths: apart,
    touching and overlapping."""

    from core.morphology.mechanism.linkage.packaging import pip_servo_pad_gap_mm
    from core.optimization.study import MechanismProblem

    config = load()
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(9)
    signs = set()
    for packaging in (config.packaging, dataclasses.replace(config.packaging, overlap_depth=False)):
        for _ in range(60):
            x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
            if x is None:
                continue
            finger = decode(x)
            for depth in np.arange(0.0, 12.01, 0.5):
                posed = dataclasses.replace(finger, pad_offsets_mm=(float(depth), finger.pad_offsets_mm[1]))
                got = pip_servo_pad_gap_mm(posed, packaging)
                assert got == oracles.pip_servo_pad_gap_mm(posed, packaging)
                signs.add(int(np.sign(got)))
    assert signs == {-1, 0, 1}


def test_the_moved_kernel_matches_the_array_form():
    """``motion._moved_mm`` in one numba pass (2026-12-07), bit for bit."""

    from core.morphology.mechanism.linkage.motion import _moved_mm
    from core.optimization.study import MechanismProblem

    config = load()
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(8)
    checked = 0
    for _ in range(200):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        finger = decode(x)
        for q in (np.radians(np.arange(0.0, 181.0, 1.0)), np.radians([30.0]), np.radians([10.0, 10.5])):
            sweep = finger.sweep_pip(q)
            got = _moved_mm(finger, config.packaging, sweep.b, sweep.bp, sweep.tip)
            np.testing.assert_array_equal(got, oracles.moved_mm(finger, config.packaging, sweep.b, sweep.bp,
                                                                   sweep.tip))
            checked += 1
    assert checked > 100


def test_the_pip_sweep_kernel_keeps_going_where_the_circles_share_a_centre():
    """Where ``A' - (B - B')`` lands on ``A`` (``B - B' == A' - A``: a
    parallelogram at extension) the circles' centres coincide: the arrays
    gave NaN there and went on; so does the kernel (it raised before)."""

    from core.morphology.mechanism.linkage import _kernels
    from core.morphology.mechanism.linkage.model import _close_circles

    a, ap, bp, b = (np.array(v) for v in ((10.0, 0.0), (12.0, 5.0), (40.0, 0.0), (42.0, 5.0)))
    q = np.array([0.0, 0.1, 0.2])
    moving, fixed = float(np.linalg.norm(b - ap)), float(np.linalg.norm(bp - a))
    tolerance = 1e-10 * max(1.0, moving ** 2)
    got_bp, got_b, _ = _kernels.pip_sweep(q, a, ap, b, bp, moving, fixed, 1.0, tolerance)
    with np.errstate(divide="ignore", invalid="ignore"):
        bar = np.stack((np.cos(-q) * (b - bp)[0] - np.sin(-q) * (b - bp)[1],
                        np.sin(-q) * (b - bp)[0] + np.cos(-q) * (b - bp)[1]), axis=1)
        expected_bp, count = _close_circles(ap - bar, a, moving, fixed, 1)
    assert len(got_bp) == count
    np.testing.assert_array_equal(got_bp, expected_bp)
    np.testing.assert_array_equal(got_b, expected_bp + bar[:count])
    assert np.isnan(got_bp[0]).all()


def test_the_research_configs_check_the_linkage_against_the_pip_servo_as_the_prototype():
    """Research (2026-12-11, user): the prototype's pins (pivot diameters) and its PIP servo checks, the bar A-B'
    included; from 2026-12-07 research checked no linkage part against the PIP servo."""

    import glob

    from core.morphology.mechanism.linkage.packaging import layout

    root = Path(__file__).resolve().parents[1]

    def servo_pairs(path):
        values = read_config_file(path, ())
        values.pop("mechanism", None)
        values.pop("output", None)
        config = MECHANISM.config_from_mapping(MECHANISM.split_settings(values)[0])
        checked = layout(config.packaging)
        pairs = {p.key for p in (*checked.pairs, *checked.kept) if "pip_servo" in p.key or "pip_shaft" in p.key}
        return config, pairs

    prototype, expected = servo_pairs(root / "scripts/optimize/prototype/config.yaml")
    assert ("a_pin", "pip_servo") in expected and ("b_pin", "pip_servo") in expected
    files = [Path(f) for f in sorted(glob.glob(str(root / "scripts/research/**/*.yaml"), recursive=True))
             if read_config_file(Path(f), ()).get("mechanism") == "linkage"]
    assert len(files) > 5
    for path in files:
        config, pairs = servo_pairs(path)
        assert pairs == expected, (path.name, pairs ^ expected)
        assert config.packaging.driver_link_servo_check
        diameters = ("a_pivot_diameter_mm", "ap_pivot_diameter_mm", "b_pivot_diameter_mm", "bp_pivot_diameter_mm")
        assert ([getattr(config.packaging, k) for k in diameters]
                == [getattr(prototype.packaging, k) for k in diameters]), path.name

def test_research_and_prototype_pads_sit_flush_and_are_cut_around_their_own_pins():
    """2026-12-10 (user): in research and the prototype each pad is flush on its
    link line (depth held at 0) and cut away in hardware around its own body's
    pin housings (they move with it): those pairs are not kept out. The other
    body's pins move against the pad and stay checked, as do the pads against
    each other and the servos. A study config keeps its own pins kept out too."""

    import glob

    from core.morphology.mechanism.linkage.packaging import layout

    root = Path(__file__).resolve().parents[1]
    own = {tuple(sorted(pair)) for pair in (("proximal_pad", "a_pin"), ("proximal_pad", "ap_pin"),
                                            ("distal_pad", "b_pin"), ("distal_pad", "bp_pin"))}
    other = {tuple(sorted(pair)) for pair in (("proximal_pad", "b_pin"), ("proximal_pad", "bp_pin"),
                                              ("distal_pad", "a_pin"), ("distal_pad", "ap_pin"))}

    def read(path):
        values = read_config_file(path, ())
        values.pop("mechanism", None)
        values.pop("output", None)
        config = MECHANISM.config_from_mapping(MECHANISM.split_settings(values)[0])
        checked = layout(config.packaging)
        return config, {tuple(sorted(p.key)) for p in (*checked.pairs, *checked.kept)}

    files = [root / "scripts/optimize/prototype/config.yaml", root / "scripts/research/base.yaml",
             root / "scripts/research/hardware/cfl_hw.yaml"]
    for path in files:
        config, pairs = read(path)
        assert config.bounds["proximal_mount_offset_mm"] == (0.0, 0.0), path.name
        assert config.bounds["distal_mount_offset_mm"] == (0.0, 0.0), path.name
        assert config.mount_policy == "searched", path.name
        assert not own & pairs, (path.name, own & pairs)
        assert other <= pairs, (path.name, other - pairs)
        assert ("distal_pad", "proximal_pad") in pairs and ("distal_pad", "pip_servo") in pairs, path.name
    study = Path(sorted(glob.glob(str(root / "scripts/study/**/base.yaml"), recursive=True))[0])
    if read_config_file(study, ()).get("mechanism", "linkage") == "linkage":
        _, pairs = read(study)
        assert own <= pairs and other <= pairs


def test_a_dorsal_bow_limit_lets_the_bars_bow_further_away_from_the_pads():
    """``linkage_bar_sagitta_dorsal_max_mm`` (2026-12-07): a bar running toward
    ``+X`` bows dorsally with a positive sagitta, one running back with a
    negative one; the palmar side keeps ``linkage_bar_sagitta_max_mm``. Without
    it the limits are the same both ways, the sagittas as before."""

    from core.morphology.mechanism.linkage.motion import bar_sagitta_limits, coverage_with_bars, sagitta_grid
    from core.optimization.linkage.evaluate import evaluation_poses_rad

    assert bar_sagitta_limits((0, 0), (10, 3), 5.0) == (5.0, 5.0)
    assert bar_sagitta_limits((0, 0), (10, 3), 5.0, 10.0) == (5.0, 10.0)
    assert bar_sagitta_limits((10, 0), (0, 3), 5.0, 10.0) == (10.0, 5.0)
    assert sagitta_grid((2.0, 3.0)) == (0.0, -1.0, 1.0, -2.0, 2.0, 3.0)
    assert sagitta_grid(2.0) == sagitta_grid((2.0, 2.0))

    config = load("goal.loss.include_linkage_occlusion=true", "goal.loss.linkage_occlusion_width_mm=6")
    from core.optimization.study import MechanismProblem

    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(12)
    dorsal = farther = 0
    for _ in range(150):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        try:
            finger = decode(x)
        except ValueError:
            continue
        poses = evaluation_poses_rad(config.required_rom_rad)
        args = (finger, config.packaging, poses, True, 6.0)
        same = coverage_with_bars(*args, 5.0)
        assert coverage_with_bars(*args, 5.0, None, None) == same  # no dorsal limit: as before
        assert coverage_with_bars(*args, 5.0, None, 5.0) == same  # a dorsal limit equal to it: the same
        wide, (s_driver, s_coupler) = coverage_with_bars(*args, 5.0, None, 10.0)
        j = finger.joint
        for (start, end), sagitta in (((j.a, j.bp), s_driver), ((j.ap, j.b), s_coupler)):
            negative, positive = bar_sagitta_limits((start.x_mm, start.z_mm), (end.x_mm, end.z_mm), 5.0, 10.0)
            assert -negative - 1e-9 <= sagitta <= positive + 1e-9
            farther += abs(sagitta) > 5.0
        dorsal += 1
    assert dorsal > 30


def test_an_uncapped_extension_range_reaches_the_other_pivots_housing():
    """``goal.pads.extension_mm: [0, null]`` (2026-12-07): each pad's inner end
    searched on its own from just over its housing to the other pivot's
    housing; a design maps to coordinates and back."""

    from core.optimization.linkage.search import from_design
    from core.optimization.study import MechanismProblem

    config = load("goal.pads.extension_mm=[0, null]")
    assert config.pad_extension_max_mm == math.inf
    radius = config.packaging.pivot_radius_mm
    problem = MechanismProblem(MECHANISM, config)
    rng = np.random.default_rng(4)
    seen = []
    for _ in range(300):
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is None:
            continue
        d = dict(zip(VARIABLE_NAMES, x))
        room = (d["b_x_mm"] - radius("b")) - (d["a_x_mm"] + radius("a"))
        e_a = d["ap_x_mm"] + d["app_offset_mm"] - d["a_x_mm"] - radius("a")
        e_b = d["b_x_mm"] - radius("b") - (d["bp_x_mm"] - d["bpp_offset_mm"])
        assert -0.15 <= e_a <= room + 0.15 and -0.15 <= e_b <= room + 0.15
        seen.append((e_a, e_b, e_a / room if room > 0.0 else 0.0, e_b / room if room > 0.0 else 0.0))
        back = dict(zip(MECHANISM.search_names(config), from_design(x, config)))
        assert problem.to_mm(problem.to_steps(x)) is not None
        assert back["app_share"] == (pytest.approx(e_a / room, abs=0.01) if room > 0.0 else 0.0)
    seen = np.array(seen)
    assert len(seen) > 50 and seen.max() > 12.0  # past the old cap
    assert abs(np.corrcoef(seen[:, 2], seen[:, 3])[0, 1]) < 0.3  # each end's share of the room on its own
