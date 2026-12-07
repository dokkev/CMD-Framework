"""Every mechanism's evaluation against ``data/collision_reference.npz``: the
numbers the code gave at the commit that wrote it (``data/make_collision_reference.py``,
2026-12-06), so the collision path can be made faster without changing them.

Per config: every constraint and report number of each design, and for the
linkage each checked pair's gap at every sample of its motion. Equal within
1e-9 (mm, deg, or the number's own unit)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

from core.optimization.mechanism import mechanism

DATA = Path(__file__).resolve().parent / "data"
REFERENCE = DATA / "collision_reference.npz"
TOLERANCE = 1e-9

_spec = importlib.util.spec_from_file_location("make_collision_reference", DATA / "make_collision_reference.py")
_maker = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_maker)


@pytest.fixture(scope="module")
def stored():
    return dict(np.load(REFERENCE))


def _config(name):
    mech_name, path, overrides = _maker.CONFIGS[name]
    found = mechanism(mech_name)
    return found, _maker.load_config(found, _maker.ROOT / path, overrides)


@pytest.mark.parametrize("name", list(_maker.CONFIGS))
def test_every_constraint_and_report_number_is_as_stored(stored, name):
    found, config = _config(name)
    xs, keys, values = stored[f"{name}/x"], list(stored[f"{name}/keys"]), stored[f"{name}/values"]
    mismatches = []
    for i, (padded, expected) in enumerate(zip(xs, values)):
        x = tuple(float(v) for v in padded[~np.isnan(padded)])
        e = found.evaluate(x, config)
        row = {} if e is None else {**{f"g:{k}": float(v) for k, v in e.constraints.items()},
                                    **{f"r:{k}": v for k, v in _maker.numbers(found.report(e)).items()}}
        got = np.array([row.get(k, np.nan) for k in keys])
        same = np.isclose(got, expected, rtol=0.0, atol=TOLERANCE, equal_nan=True)
        if not same.all():
            mismatches.append((i, [(keys[j], expected[j], got[j]) for j in np.flatnonzero(~same)][:4]))
    assert not mismatches, f"{len(mismatches)} of {len(xs)} designs differ, e.g. {mismatches[:3]}"


@pytest.mark.parametrize("name", [n for n, (m, _, _) in _maker.CONFIGS.items() if m == "linkage"])
def test_every_pair_gap_along_the_motion_is_as_stored(stored, name):
    from core.morphology.mechanism.linkage.design import decode
    from core.morphology.mechanism.linkage.motion import _gaps
    from core.optimization.linkage.evaluate import motion_settings

    found, config = _config(name)
    settings = motion_settings(config)
    xs = stored[f"{name}/x"]
    prefix = f"{name}/gaps/"
    by_design: dict[int, dict[tuple[str, ...], np.ndarray]] = {}
    for key, value in stored.items():
        if key.startswith(prefix):
            index, pair = key[len(prefix):].split("/", 1)
            by_design.setdefault(int(index), {})[tuple(pair.split("|"))] = value
    assert len(by_design) > 50
    for index, expected in by_design.items():
        padded = xs[index]
        finger = decode(tuple(float(v) for v in padded[~np.isnan(padded)]), config.link_length_resolution_mm)
        sweep = finger.sweep_pip(np.radians(np.arange(0.0, 181.0, 3.0)))
        got = _gaps(finger, config.packaging, settings, sweep.b, sweep.bp, sweep.tip)
        assert set(got) == set(expected), index
        for pair, gap in expected.items():
            np.testing.assert_allclose(got[pair], gap, rtol=0.0, atol=TOLERANCE, err_msg=f"design {index}, {pair}")


@pytest.mark.parametrize("name", [n for n, (m, _, _) in _maker.CONFIGS.items() if m.startswith("linkage")])
def test_all_pairs_in_one_kernel_pass_match_the_pairs_one_at_a_time(name):
    """``margins`` hands the pairs to one kernel call (2026-12-07): every pair's
    margin, snapped and not, at the motion's samples and in the extended pose
    (over the MCP angles), as ``_gap`` gives them pair by pair, bit for bit."""

    from core.morphology.mechanism.linkage.design import decode
    from core.morphology.mechanism.linkage.packaging import assembly, poses, reference_poses
    from core.morphology.packaging._all_pairs import plan
    from core.morphology.packaging.assembly import margins
    from oracles import margins_by_pair

    found, config = _config(name)
    packaging = config.packaging
    rng = np.random.default_rng(2)
    stored = dict(np.load(REFERENCE))[f"{name}/x"]
    kernel_rows = compared = 0
    for padded in stored[rng.permutation(len(stored))[:120]]:
        try:
            finger = decode(tuple(float(v) for v in padded[~np.isnan(padded)]), config.link_length_resolution_mm)
        except ValueError:
            continue
        built = assembly(finger, packaging)
        sweep = finger.sweep_pip(np.radians(np.arange(0.0, 181.0, 2.0)))
        cases = [poses(finger, sweep.b, sweep.tip, sweep.bp, config.mcp_samples_rad),
                 reference_poses(finger, config.mcp_samples_rad),
                 reference_poses(finger, np.asarray(config.mcp_servo_angles_rad))]
        for posed in cases:
            for pairs in (None, built.layout.pairs[::2], built.layout.kept):
                for snap in (True, False):
                    fast = margins(built, posed, packaging, pairs, snap)
                    slow = margins_by_pair(built, posed, packaging, pairs, snap)
                    assert list(fast) == list(slow)
                    for key in slow:
                        np.testing.assert_array_equal(fast[key], slow[key], err_msg=f"{key}")
                        compared += 1
                    chosen = (*built.layout.pairs, *built.layout.kept) if pairs is None else tuple(pairs)
                    kernel_rows += plan(built, posed, chosen)[0].kinds.size
    assert compared > 1000 and kernel_rows > compared / 2
