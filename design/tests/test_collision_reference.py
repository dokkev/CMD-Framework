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
