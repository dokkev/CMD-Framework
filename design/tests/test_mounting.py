"""The study's mounting policy (core.optimization.mounting): each pad at the
least depth its own joint hardware needs, within what that hardware supports."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from core.optimization.analysis.tradeoff import Modules, with_modules
from core.optimization.linkage.search import from_design, search_names, to_design
from core.optimization.mechanism import mechanism
from core.optimization.mounting import footprint_reach_mm, mounting
from core.optimization.study import load_yaml

import oracles

CONFIG = Path(__file__).resolve().parents[1] / "scripts" / "optimize" / "prototype" / "config.yaml"
RULES = (  # the hardware these tests were written for (pivots 6/10/6/6 mm, 5 mm pads)
    "goal.pads.proximal.mount_offset_mm=[0, 10]", "goal.pads.distal.mount_offset_mm=[0, 10]",
    "goal.collision.check.pads_and_own_pins=true",  # before 2026-12-10: depth searched, pads kept off the pins
    "goal.pads.extend_past_pivots=false", 
    "goal.link.oa_ratio=[null, null]", "goal.link.bc_ratio=[null, null]", 
    "goal.collision.param.pivot_diameter_mm.a=6", "goal.collision.param.pivot_diameter_mm.a_prime=10", "goal.collision.param.pivot_diameter_mm.b=6", "goal.collision.param.pivot_diameter_mm.b_prime=6", "goal.pads.proximal.height_mm=5", "goal.pads.distal.height_mm=5", "goal.link.finger_length_mm=[90, 110]", "goal.alignment.contact_faces=false", "goal.pads.proximal.length_mm=[20, null]",
         "goal.pads.distal.length_mm=[25, null]", "goal.collision.check.a_pin_and_pip_servo=false",
         "goal.collision.check.a_pin_and_a_prime_pin=true", "goal.hardware.pip_servo.tilt_angle_deg=[10, 10]",
         "goal.hardware.pip_servo.tilt_step_deg=1", "goal.pads.proximal.past_icr_max_mm=null",
         "goal.link.distal_length_mm=[25, null]", "goal.link.joint_span_ratio=[null, null]",
         "goal.link.proximal_length_ratio=[null, null]", "goal.link.distal_length_ratio=[null, null]",
         "goal.pads.on_links=false", "goal.motion.required_flexion_deg=120",
         "goal.pads.mount_policy=shallowest_supported",
         # as before 2026-12-06: pad ends free, one floor 0.2, straight line-wide bars off the servo layer
         "goal.pads.extension_mm=null", "goal.transmission.ma_min=0.2", "solver.objectives=[c_pad_mean, ma_wc]",
         "goal.loss.linkage_occlusion_width_mm=0", "goal.loss.linkage_bar_sagitta_max_mm=0",
         "goal.collision.check.a_b_prime_bar_and_pip_servo=false")
LINKAGE, REVOLUTE = mechanism("linkage"), mechanism("revolute")
CODE = [40.6, 66.0, 0.0, 44.4, 12.1, 56.9, 6.0, 10.0, 33.9, 0.0, -7.0, -12.1, 0.0, 0.0]
"""Both pads short of their pins: the proximal one ends 3 mm before A, the distal one starts 3 mm past B."""
CODE_UNDER_B = [*CODE[:11], -5.0, 0.0, 3.0]
"""The distal pad run back under B (its end 4.1 mm behind B), at the policy's depth."""
DD = [45.0, 55.0, 30.0, 29.0, 0.0, 0.0, 90.0]
"""Both pads short of the servo's disk (9.5 mm about A)."""


def load(*extra: str):
    return (load_yaml(LINKAGE, CONFIG, (*RULES, *extra))[0], load_yaml(REVOLUTE, CONFIG, (*RULES, *extra))[0])


def test_a_pad_short_of_its_hardware_mounts_on_its_line():
    code, dd = load()
    for name, x, config in (("linkage", CODE, code), ("revolute", DD, dd)):
        found = mounting(name, x, config)
        assert found.depths_mm == (0.0, 0.0) and found.cases == ("A", "A")


def test_a_pad_under_its_hardware_mounts_at_the_least_depth_that_clears_it():
    code, dd = load()
    # CoDe: the distal pad under B, as deep as B's housing reaches, no deeper.
    found = mounting("linkage", CODE_UNDER_B, code)
    radius = code.packaging.pivot_radius_mm("b")
    assert found.depths_mm == (0.0, pytest.approx(radius)) and found.cases == ("A", "B")
    assert found.native_mm[1] == pytest.approx(radius)
    # The 2R-DD: the least depth depends on how far the pad runs under the servo.
    partly = mounting("revolute", [45.0, 55.0, 40.0, 29.0, 0.0, 0.0, 90.0], dd)  # its end 5 mm short of A
    fully = mounting("revolute", [45.0, 55.0, 40.0, 29.0, 0.0, 0.0, 0.0], dd)  # under the servo laid back
    servo = dd.goal.packaging.pip_servo.radius_mm
    assert partly.cases[0] == fully.cases[0] == "B"
    assert 0.0 < partly.depths_mm[0] < servo and fully.depths_mm[0] == pytest.approx(servo)
    # The least: a step shallower collides, as the evaluator sees it.
    shallower = [45.0, 55.0, 40.0, 29.0, 0.0, round(partly.depths_mm[0] - 0.1, 9), 90.0]
    assert REVOLUTE.evaluate(shallower, dd).constraints["static_pip_servo_pad_mm"] > 0.0


def test_the_two_depths_are_independent():
    code, dd = load()
    assert mounting("linkage", CODE_UNDER_B, code).depths_mm == (0.0, 3.0)
    assert mounting("revolute", [45.0, 55.0, 40.0, 29.0, 0.0, 0.0, 90.0], dd).cases == ("B", "A")


def test_the_2r_dds_servo_supports_its_distal_pad_only_when_the_depths_are_aligned():
    _, dd = load()
    # The servo is on the proximal body; the distal pad hangs from a truss off
    # the output at A: under the servo it would need a spacer (case C).
    under = [45.0, 55.0, 30.0, 4.0, 0.0, 0.0, 90.0]
    found = mounting("revolute", under, dd)
    assert found.native_mm[1] == 0.0 and found.cases[1] == "C" and not found.supported
    # Aligned: one depth for both pads, the deeper least one, the distal pad
    # carried to the servo's reach.
    _, aligned = load("goal.alignment.contact_faces=true")
    both = [45.0, 55.0, 44.0, 4.0, 0.0, 0.0, 90.0]  # the proximal pad under the servo's lowest too
    found = mounting("revolute", both, aligned)
    servo = aligned.goal.packaging.pip_servo.radius_mm
    assert found.depths_mm == (servo, servo) and found.native_mm == (pytest.approx(servo), pytest.approx(servo))
    assert found.cases == ("B", "B")
    x = [45.0, 55.0, 44.0, 4.0, servo, servo, 90.0]
    assert REVOLUTE.evaluate(x, aligned).constraints["bounds_mount_depth_mm"] == 0.0
    # The proximal pad only partly under it: the servo carries it no deeper
    # than its housing reaches over the pad, short of the distal pad's depth.
    found = mounting("revolute", [45.0, 55.0, 40.0, 4.0, 0.0, 0.0, 90.0], aligned)
    assert found.depths_mm == (8.7, 8.7) and found.native_mm == (8.1, pytest.approx(servo))
    assert found.cases == ("C", "B")
    # A proximal pad short of the servo would hang at that depth with nothing over it.
    assert mounting("revolute", under, aligned).cases == ("C", "B")


def test_a_servo_housing_carries_its_own_segments_pad_as_deep_as_it_reaches_over_it():
    code, dd = load()
    # CoDe: A' low, the PIP servo hangs below OA over the proximal pad's end,
    # short of A. The servo is fixed on the proximal segment: it carries the
    # pad (2026-11-05), at the least depth clearing it.
    low = [*CODE[:4], 6.0, *CODE[5:10], -6.9, *CODE[11:]]
    found = mounting("linkage", low, code)
    assert found.cases == ("B", "A") and found.depths_mm[0] == found.native_mm[0] == 2.5
    assert LINKAGE.evaluate([*low[:12], 0.0, 0.0], code).constraints["bounds_mount_depth_mm"] == pytest.approx(2.5)
    assert LINKAGE.evaluate([*low[:12], 2.5, 0.0], code).constraints["bounds_mount_depth_mm"] == 0.0
    # The 2R-DD's alike: the servo's footprint over the pad, not its whole reach.
    partly = mounting("revolute", [45.0, 55.0, 40.0, 29.0, 0.0, 0.0, 90.0], dd)  # its end 5 mm short of A
    assert partly.native_mm[0] == 8.1 < dd.goal.packaging.pip_servo.radius_mm


def test_a_housing_reaches_only_over_the_span_it_shares_with_the_pad():
    disk = np.array([(10.0 * math.cos(t), 10.0 * math.sin(t)) for t in np.linspace(0.0, 2.0 * math.pi, 721)])
    assert footprint_reach_mm(disk, (-20.0, 20.0), 0.0) == pytest.approx(10.0)  # under its lowest point
    assert footprint_reach_mm(disk, (-20.0, -6.0), 0.0) == pytest.approx(8.0, abs=1e-3)  # 6 mm short of it
    assert footprint_reach_mm(disk, (-20.0, -6.0), 0.5) == pytest.approx(8.5, abs=1e-3)  # plus the clearance
    assert footprint_reach_mm(disk, (12.0, 20.0), 0.5) == 0.0  # the pad skirts it: nothing over the pad


def test_a_depth_beyond_the_native_support_is_no_design():
    # Deeper than the allowed range: B's housing needs 3 mm, 2 are allowed.
    capped, _ = load("goal.pads.distal.mount_offset_mm=[0, 2]")
    found = mounting("linkage", CODE_UNDER_B, capped)
    assert found.cases[1] == "C" and not found.supported
    assert LINKAGE.evaluate([*CODE_UNDER_B[:13], 2.0], capped).constraints["bounds_mount_depth_mm"] > 0.0


def test_an_evaluated_design_must_carry_the_policys_depths():
    code, _ = load()
    assert LINKAGE.evaluate(CODE_UNDER_B, code).constraints["bounds_mount_depth_mm"] == 0.0
    deeper = [*CODE_UNDER_B[:13], 3.5]  # hung lower than it needs
    shallower = [*CODE_UNDER_B[:13], 0.0]  # into B's housing
    assert LINKAGE.evaluate(deeper, code).constraints["bounds_mount_depth_mm"] == pytest.approx(0.5)
    assert LINKAGE.evaluate(shallower, code).constraints["bounds_mount_depth_mm"] == pytest.approx(3.0)
    # The search sets them, not searches them: its vector is the geometry evaluated.
    assert not any("mount" in name for name in search_names(code))
    assert to_design(from_design(CODE_UNDER_B, code), code) == tuple(CODE_UNDER_B)


def test_the_pads_against_each_other_and_the_motion_stay_the_evaluators():
    code, _ = load()
    # A thick pair: the depths are the policy's whatever the thickness (the
    # hardware is above the pads), and are not deepened to dodge the fold.
    thick = with_modules(code, Modules(20.0, 16.0, 35.0, 16.0))
    thin = with_modules(code, Modules(20.0, 3.0, 35.0, 3.0))
    assert mounting("linkage", CODE_UNDER_B, thick) == mounting("linkage", CODE_UNDER_B, thin)
    evaluation = LINKAGE.evaluate(CODE_UNDER_B, thick)
    static = [name for name in evaluation.constraints if name.startswith(("bounds_", "static_"))]
    assert all(evaluation.constraints[name] <= 0.0 for name in static)  # it mounts, extended
    assert not evaluation.feasible and evaluation.constraints["f_motion_deg"] > 0.0  # the pads meet in the fold


def test_the_policy_is_the_studys_and_one_per_pad():
    code, dd = load()
    assert code.mount_policy == dd.goal.mount_policy == "shallowest_supported"
    production, _ = load("goal.pads.mount_policy=searched")
    assert production.mount_policy == "searched"
    assert LINKAGE.evaluate([*CODE_UNDER_B[:13], 3.5], production).constraints["bounds_mount_depth_mm"] == 0.0
    # Aligned, CoDe's pads share the deeper least depth too, each against its own housings.
    aligned, _ = load("goal.alignment.contact_faces=true")
    found = mounting("linkage", CODE_UNDER_B, aligned)
    assert found.depths_mm == (3.0, 3.0) and found.cases[1] == "B"


def test_the_2r_dd_searches_no_depth():
    from core.optimization.revolute.search import search_names as revolute_names

    code, dd = load()
    assert not any("drop" in name for name in revolute_names(dd))
    assert len(revolute_names(dd)) == len(revolute_names(load("goal.pads.mount_policy=searched")[1])) - 2


def test_the_belt_2rs_servo_on_a_prime_carries_the_proximal_pad_running_under_it():
    belt = mechanism("revolute_parallel")
    config = load_yaml(belt, CONFIG, (*RULES, "goal.hardware.pulley_radius_mm=6"))[0]
    # The proximal pad ends 3 mm short of A (clear of its pin); the servo on A' 5 mm above A
    # reaches 4.2 mm below OA over it: the pad mounts that deep, on the servo's housing.
    low = [45.0, 45.0, 42.0, 3.0, 0.0, 0.0, 10.0, 0.0, 5.0]
    found = mounting("revolute_parallel", low, config)
    assert found.cases == ("B", "A") and found.depths_mm == found.native_mm == (4.2, 0.0)
    # The idealized 2R (A's pin alone) puts it on the line; so does the servo 15 mm up.
    ideal = load_yaml(mechanism("revolute_idealized"), CONFIG, RULES)[0]
    assert mounting("revolute_idealized", low[:7], ideal).depths_mm == (0.0, 0.0)
    assert mounting("revolute_parallel", [*low[:8], 15.0], config).depths_mm == (0.0, 0.0)
    # The search sets the drops: none searched, its designs at the policy's depths.
    assert not any("drop" in name for name in belt.search_names(config))
    x = [*low[:4], 0.0, 4.2, *low[6:]]  # distal_drop_mm, proximal_drop_mm
    assert belt.evaluate(x, config).constraints["bounds_mount_depth_mm"] == 0.0
    assert belt.evaluate(low, config).constraints["bounds_mount_depth_mm"] == pytest.approx(4.2)
    assert belt.to_design(belt.from_design(x, config), config) == pytest.approx(tuple(x))


RCJ = mechanism("rcj")
RCJ_X = [36.0, 9.5, 35.0, 36.0, 8.6, 0.0, 0.0, 10.0]
"""The proximal pad to A (under its roller and the servo, tilted 10 deg), the distal one 8.6 mm past B (under its roller's side)."""


def test_the_rcj_mounts_each_pad_under_its_own_roller():
    from core.optimization.mounting import disk_reach_mm

    config = load_yaml(RCJ, CONFIG, (*RULES,))[0]
    found = mounting("rcj", RCJ_X, config)
    # The proximal pad reaches A: the roller's (and the servo's) lowest point, r below OA.
    assert found.cases == ("B", "B") and found.depths_mm[0] == found.native_mm[0] == 9.5
    # The distal pad starts 8.6 mm past B: as deep as the roller's side there, sqrt(9.5^2 - 8.6^2).
    assert found.depths_mm[1] == found.native_mm[1] == pytest.approx(4.1)
    assert disk_reach_mm((0.0, 0.0), 9.5, (8.6, 30.0)) == pytest.approx((9.5 ** 2 - 8.6 ** 2) ** 0.5)
    x = [*RCJ_X[:5], *found.depths_mm[::-1], 10.0]  # distal_drop_mm, proximal_drop_mm, the tilt
    assert RCJ.evaluate(x, config).constraints["bounds_mount_depth_mm"] == 0.0
    assert RCJ.evaluate(RCJ_X, config).constraints["bounds_mount_depth_mm"] == pytest.approx(9.5)
    # The search sets them: no drop searched, and its designs carry the policy's depths.
    assert not any("drop" in name for name in RCJ.search_names(config))
    assert RCJ.to_design(RCJ.from_design(x, config), config) == tuple(x)
    # A roller larger than the depth range allows (r 12 > 10 mm): a spacer, no design.
    big = mounting("rcj", [33.0, 12.0, 33.0, 33.0, 8.6, 0.0, 0.0, 10.0], config)
    assert big.cases[0] == "C" and not big.supported


def test_the_idealized_rcj_mounts_its_pads_under_its_rollers_alone():
    rcj = load_yaml(RCJ, CONFIG, (*RULES,))[0]
    ideal = load_yaml(mechanism("rcj_idealized"), CONFIG, (*RULES,))[0]
    # The proximal pad ending 6 mm short of A: under the untilted servo's floor, 9.5 mm;
    # without the servo, under the roller's side alone, sqrt(9.5^2 - 6^2) = 7.37.
    short = [36.0, 9.5, 35.0, 30.0, 8.6, 0.0, 0.0, 0.0]
    assert mounting("rcj", short, rcj).depths_mm[0] == 9.5
    found = mounting("rcj_idealized", short, ideal)
    assert found.depths_mm[0] == found.native_mm[0] == pytest.approx(7.4)
    # Its rollers as small as A's pin housing: the pads as shallow as they are.
    assert ideal.bounds["roller_radius_mm"][0] == ideal.goal.packaging.pivot_radius_mm("a") == 3.0
    small = mounting("rcj_idealized", [36.0, 4.0, 35.0, 36.0, 8.6, 0.0, 0.0, 0.0], ideal)
    assert small.depths_mm == (4.0, 0.0) and small.cases == ("B", "A")


def test_the_linkage_mounting_is_the_one_its_checks_give_pad_by_pad():
    """The mounting's search with its checks made once per design and each pad
    checked only when read (``linkage_clear``, 2026-12-07) against the search
    as written before: the whole finger posed at each pair of depths, both
    pads' pin gaps (``rect_disk_gap_mm``) and the servo gap through the
    assembly's margin; from many first depths, on many designs."""

    import dataclasses

    from core.geometry.primitives import rect_disk_gap_mm
    from core.morphology.mechanism.linkage.design import decode
    from core.morphology.mechanism.linkage.packaging import pad_offsets, pad_spans
    from core.optimization import mounting as M
    from core.optimization.mechanism import read_config_file
    from core.optimization.study import MechanismProblem

    def own_pin_gaps(finger, packaging):
        spans, offs = pad_spans(finger, packaging), pad_offsets(finger, packaging)
        p_span, d_span = spans["proximal_pad"], spans["distal_pad"]
        p_top, d_top = -offs["proximal_pad"], -offs["distal_pad"]
        p_bot, d_bot = p_top - packaging.proximal_pad.height_mm, d_top - packaging.distal_pad.height_mm
        j, r = finger.joint, packaging.pivot_radius_mm
        p_box, d_box = (p_span.start_mm, p_span.end_mm, p_bot, p_top), (d_span.start_mm, d_span.end_mm, d_bot, d_top)
        return (min(rect_disk_gap_mm(p_box, (j.a.x_mm, j.a.z_mm), r("a")),
                    rect_disk_gap_mm(p_box, (j.ap.x_mm, j.ap.z_mm), r("ap"))),
                min(rect_disk_gap_mm(d_box, (0.0, 0.0), r("b")),
                    rect_disk_gap_mm(d_box, (j.bp.x_mm - j.b.x_mm, j.bp.z_mm - j.b.z_mm), r("bp"))))

    def clear_before(finger, packaging):
        def clear(depths):
            posed = dataclasses.replace(finger, pad_offsets_mm=(float(depths[0]), float(depths[1])))
            gaps = own_pin_gaps(posed, packaging)
            proximal = gaps[0] >= -M.TOLERANCE_MM
            if proximal and packaging.pip_servo_pad_check:
                proximal = oracles.pip_servo_pad_gap_mm(posed, packaging) >= -M.TOLERANCE_MM
            return [proximal, gaps[1] >= -M.TOLERANCE_MM]
        return clear

    root = Path(__file__).resolve().parents[1]
    rng = np.random.default_rng(4)
    searched = ("goal.pads.proximal.mount_offset_mm=[0, 10]", "goal.pads.distal.mount_offset_mm=[0, 10]")
    for path, overrides in (("scripts/study/cfl.yaml", ()), ("scripts/optimize/prototype/config.yaml", searched)):
        values = read_config_file(root / path, overrides)  # (the prototype's depths searched, as before 2026-12-10)
        values.pop("mechanism", None)
        values.pop("output", None)
        config = LINKAGE.config_from_mapping(LINKAGE.split_settings(values)[0])
        problem = MechanismProblem(LINKAGE, config)
        caps, resolution = M._caps(config), config.resolution_mm
        tried = deep = 0
        for _ in range(150):
            x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
            if x is None:
                continue
            try:
                finger = decode(x, config.link_length_resolution_mm)
            except ValueError:  # the rounded bars do not close: no design
                continue
            finger = dataclasses.replace(finger, pad_offsets_mm=(0.0, 0.0))
            for guesses in ((0.0, 0.0), tuple(rng.uniform(0.0, 6.0, 2))):
                expected = M.shallowest(clear_before(finger, config.packaging), guesses, caps, resolution)
                assert M.shallowest(M.linkage_clear(finger, config.packaging), guesses, caps, resolution) == expected
                deep += any(d is not None and d > 0.0 for d in expected)
            tried += 1
        assert tried > 30 and deep > 10


@pytest.mark.parametrize("mech_name, path", [("linkage", "scripts/study/cfl.yaml"),
                                             ("revolute", "scripts/study/2r_dd.yaml"),
                                             ("revolute_parallel", "scripts/study/2r_remote.yaml"),
                                             ("rcj", "scripts/study/rcj.yaml")])
def test_checking_each_pad_when_read_gives_the_mounting_of_checking_both(monkeypatch, mech_name, path):
    """The search reads a pad's check only while that pad moves (2026-12-07):
    every mechanism's mountings are those it gives with both pads checked at
    every depth it tries."""

    from core.optimization import mounting as M
    from core.optimization.mechanism import read_config_file
    from core.optimization.study import MechanismProblem

    found = mechanism(mech_name)
    values = read_config_file(Path(__file__).resolve().parents[1] / path, ())
    values.pop("mechanism", None)
    values.pop("output", None)
    config = found.config_from_mapping(found.split_settings(values)[0])
    problem = MechanismProblem(found, config)
    rng = np.random.default_rng(11)
    designs = []
    while len(designs) < 120:
        x = problem.to_mm(np.round(problem.xl + rng.random(problem.n_var) * (problem.xu - problem.xl)))
        if x is not None:
            designs.append(x)

    def mountings():
        M._CACHE.clear()
        out = []
        for x in designs:
            try:
                out.append(M.mounting(mech_name, x, config))
            except ValueError:
                out.append(None)
        return out

    lazy = mountings()

    class Eager(M._LazyAnswers):
        def __init__(self, checks):
            super().__init__(checks)
            for index in range(len(checks)):
                self[index]

    monkeypatch.setattr(M, "_LazyAnswers", Eager)
    assert mountings() == lazy
    assert sum(m is not None and any(d is not None and d > 0.0 for d in m.depths_mm) for m in lazy) > 10
