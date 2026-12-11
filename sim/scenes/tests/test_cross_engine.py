"""Cross-engine geometry tests: one pad spec, the same collision representation in every engine, and the same shapes
the earlier generators made (so earlier experiments stay reproducible).

Physical-geometry equality is ``design/tests/test_contact_surface.py``'s job; here only the collision representation
is compared (shape kinds, sizes, placements, hull vertices, counts), in world coordinates.

Run in the Isaac Lab environment (MuJoCo, Newton, pytest):
    cd sim/isaaclab && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run python -m pytest ../scenes/tests -q
"""

import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim"))
import scenes  # noqa: E402,F401
from core.contact_surface import CATALOG, collision_shapes  # noqa: E402
from scenes.coupon import CouponScene  # noqa: E402
from scenes.mjcf import to_mjcf  # noqa: E402

HULL_PADS = [n for n, s in CATALOG.items() if s.collision.representation == "hull"]


def _extreme(points, decimals=7):
    """The convex hull's vertices, rounded and sorted: a representation-independent identity of a convex shape."""
    p = np.asarray(points, float)
    v = p[ConvexHull(p).vertices]
    return np.array(sorted(map(tuple, np.round(v, decimals))))


def _expected_world(spec):
    out = []
    for s in collision_shapes(spec):
        if s.kind == "hull":
            out.append(("hull", _extreme(s.vertices + np.array(s.pos))))
        else:
            out.append((s.kind, (np.round(s.pos, 9), np.round(s.size, 9))))
    return out


# ---- the earlier generators -----------------------------------------------------------------------------------------
def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec); sys.modules[name] = mod; spec.loader.exec_module(mod)
    return mod


ci = _load("ci_legacy", ROOT / "sim/isaaclab/src/code_isaaclab/contact_interface.py")
LEGACY_PROFILES = {  # SiT Study 2 / A5 names -> the PadProfile the hand's generator was given
    "C": ci.PadProfile("h", ellipse_mm=4.0, across_width=True), "F": ci.PadProfile("r", ellipse_mm=6.0, across_width=True),
    "flat_hull": ci.PadProfile("flat"),
    "transverse 0.5": ci.PadProfile("t", crown_mm=0.5, across_width=True), "transverse 1": ci.PadProfile("t", crown_mm=1.0, across_width=True),
    "transverse 2": ci.PadProfile("t", crown_mm=2.0, across_width=True), "transverse 3": ci.PadProfile("t", crown_mm=3.0, across_width=True),
    "longitudinal 1": ci.PadProfile("l", crown_mm=1.0), "longitudinal 3": ci.PadProfile("l", crown_mm=3.0),
    "dome 0.5x0.5": ci.PadProfile("d", crown_mm=0.5, crown_wid_mm=0.5, dome_grid=(11, 5)), "dome 1x1": ci.PadProfile("d", crown_mm=1.0, crown_wid_mm=1.0, dome_grid=(11, 5)),
    "dome 1.5x1.5": ci.PadProfile("d", crown_mm=1.5, crown_wid_mm=1.5, dome_grid=(11, 5)), "ellipsoidal 0.5x2": ci.PadProfile("e", crown_mm=0.5, crown_wid_mm=2.0, dome_grid=(11, 5)),
}


@pytest.mark.parametrize("name", sorted(LEGACY_PROFILES))
def test_single_hulls_equal_the_hands_generator(name):
    from core.contact_surface.collision import section_points_local
    spec = CATALOG[name]; g = spec.geometry
    half = (g.length_mm * 1e-3 / 2, g.thickness_mm * 1e-3 / 2, g.width_mm * 1e-3 / 2)
    legacy, _, _ = ci.pad_mesh(half, LEGACY_PROFILES[name])
    assert np.allclose(np.asarray(legacy), section_points_local(half, g, spec.collision), atol=1e-12)


def test_wave_crests_equal_the_study2_generator():
    wp = _load("wave_pad_legacy", ROOT / "sim/newton19/wave_pad.py")
    cells, (nx, ny, cx, cy) = wp.cells()
    legacy = [_extreme(wp.crest_points(cx, cy) + np.array([x0, y0, 0.0])) for (x0, y0, _, _) in cells]
    ours = [v for k, v in _expected_world(CATALOG["W"]) if k == "hull"]
    assert len(legacy) == len(ours) == 25
    for a, b in zip(legacy, ours):
        assert np.allclose(a, b, atol=1e-9)


# ---- MuJoCo (native MJCF) -------------------------------------------------------------------------------------------
@pytest.mark.parametrize("name", sorted(CATALOG))
def test_mjcf_places_exactly_the_specs_shapes(name):
    import mujoco
    spec = CATALOG[name]
    m = mujoco.MjModel.from_xml_string(to_mjcf(CouponScene(pad=spec)))
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    pads = [i for i in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith("pad_")]
    expected = _expected_world(spec)
    assert len(pads) == len(expected) and m.ngeom == len(expected) + 2
    for gid, (kind, ref) in zip(pads, expected):
        t = mujoco.mjtGeom(int(m.geom_type[gid])).name
        if kind == "hull":
            assert t == "mjGEOM_MESH"
            k = int(m.geom_dataid[gid]); a0, n = int(m.mesh_vertadr[k]), int(m.mesh_vertnum[k])
            world = d.geom_xpos[gid] + m.mesh_vert[a0:a0 + n] @ d.geom_xmat[gid].reshape(3, 3).T
            assert np.allclose(_extreme(world, 6), np.round(ref, 6), atol=2e-6)
        else:
            pos, size = ref
            assert t == {"box": "mjGEOM_BOX", "sphere": "mjGEOM_SPHERE"}[kind]
            assert np.allclose(d.geom_xpos[gid], pos, atol=1e-9)
            assert np.allclose(m.geom_size[gid][: len(size)], size, atol=1e-9)


# ---- Newton -----------------------------------------------------------------------------------------------------------
def _newton_world(model, shape_ids):
    import newton
    tf = model.shape_transform.numpy(); scale = model.shape_scale.numpy(); types = model.shape_type.numpy()
    out = []
    for i in shape_ids:
        p, q = tf[i][:3], tf[i][3:]  # (x, y, z, w)
        from scipy.spatial.transform import Rotation as Rn
        Rm = Rn.from_quat(q).as_matrix()
        kind = newton.GeoType(int(types[i])).name
        if kind == "CONVEX_MESH":
            v = np.asarray(model.shape_source[i].vertices, float) * scale[i]
            out.append(("hull", _extreme(p + v @ Rm.T)))
        elif kind == "BOX":
            out.append(("box", (np.round(p, 9), np.round(scale[i][:3], 9))))
        elif kind == "SPHERE":
            out.append(("sphere", (np.round(p, 9), np.round(scale[i][:1], 9))))
        else:
            out.append((kind, None))
    return out


@pytest.mark.parametrize("name", sorted(CATALOG))
def test_newton_places_exactly_the_specs_shapes(name):
    import newton
    from scenes.newton_pad import add_pad_shapes
    spec = CATALOG[name]
    b = newton.ModelBuilder()
    ids = add_pad_shapes(b, spec, lambda kind, mesh=False: newton.ModelBuilder.ShapeConfig(), hydro=False)
    model = b.finalize()
    got, expected = _newton_world(model, ids), _expected_world(spec)
    assert len(got) == len(expected)
    for (gk, gv), (ek, ev) in zip(got, expected):
        assert gk == ek
        if ek == "hull":
            assert np.allclose(gv, ev, atol=2e-7)  # float32 vertices
        else:
            assert np.allclose(gv[0], ev[0], atol=1e-7) and np.allclose(gv[1], ev[1], atol=1e-7)
