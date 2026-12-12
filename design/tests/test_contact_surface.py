"""The pad geometry SSoT (``core.contact_surface``): the physical face and its collision representations.

Physical-geometry checks (envelope, the intended face) are kept apart from collision-representation checks (what each
representation adds or loses against that face): SiT Study 2 found that the two need not agree."""

import numpy as np
import pytest
from scipy.spatial import ConvexHull

from core.contact_surface import CATALOG, CollisionSpec, PadGeometry, PadSpec, collision_shapes, face_height

MM = 1e-3


def _top_height(shapes, x, y):
    """Highest collision surface at pad-frame points (m), -inf where no shape covers them."""
    h = np.full(np.broadcast(x, y).shape, -np.inf)
    for s in shapes:
        px, py = x - s.pos[0], y - s.pos[1]
        if s.kind == "box":
            hx, hy, hz = s.size
            inside = (np.abs(px) <= hx + 1e-12) & (np.abs(py) <= hy + 1e-12)
            h = np.where(inside, np.maximum(h, s.pos[2] + hz), h)
        elif s.kind == "sphere":
            r = s.size[0]; d2 = px**2 + py**2
            h = np.where(d2 < r * r, np.maximum(h, s.pos[2] + np.sqrt(np.clip(r * r - d2, 0, None))), h)
        else:
            eq = ConvexHull(s.vertices).equations; up = eq[eq[:, 2] > 1e-9]
            v = s.vertices; inside = (px >= v[:, 0].min() - 1e-12) & (px <= v[:, 0].max() + 1e-12) & (py >= v[:, 1].min() - 1e-12) & (py <= v[:, 1].max() + 1e-12)
            zt = np.min(np.stack([-(e[0] * px + e[1] * py + e[3]) / e[2] for e in up]), axis=0)
            h = np.where(inside, np.maximum(h, s.pos[2] + zt), h)
    return h


@pytest.mark.parametrize("name", sorted(CATALOG))
def test_every_collision_shape_stays_inside_the_physical_envelope(name):
    spec = CATALOG[name]; g = spec.geometry
    L, W, T = g.length_mm * MM, g.width_mm * MM, g.thickness_mm * MM
    for s in collision_shapes(spec):
        if s.kind == "box":
            lo, hi = np.array(s.pos) - s.size, np.array(s.pos) + s.size
        elif s.kind == "sphere":
            lo, hi = np.array(s.pos) - s.size[0], np.array(s.pos) + s.size[0]
            hi[2] = min(hi[2], 0.0); lo[2] = max(lo[2], -T)  # a bump's buried part lies inside the base
        else:
            pts = s.vertices + np.array(s.pos); lo, hi = pts.min(0), pts.max(0)
        assert lo[0] >= -L / 2 - 1e-9 and hi[0] <= L / 2 + 1e-9
        assert lo[1] >= -W / 2 - 1e-9 and hi[1] <= W / 2 + 1e-9
        assert lo[2] >= -T - 1e-9 and hi[2] <= 1e-9


@pytest.mark.parametrize("name", sorted(CATALOG))
def test_the_collision_face_reaches_the_physical_top_and_follows_the_intended_face(name):
    """Representation error against the intended face, sampled inside the footprint (5% margin from the edges)."""
    spec = CATALOG[name]; g = spec.geometry
    xs = np.linspace(-0.475 * g.length_mm, 0.475 * g.length_mm, 191); ys = np.linspace(-0.475 * g.width_mm, 0.475 * g.width_mm, 91)
    X, Y = np.meshgrid(xs, ys)
    top = _top_height(collision_shapes(spec), X * MM, Y * MM) / MM
    intended = face_height(g, X, Y)
    apex = top.max()
    if g.profile == "bump":  # a bump off the sampling grid: its apex is sampled at its centre
        from core.contact_surface.surface import bump_centres
        c = np.array(bump_centres(g)); apex = max(apex, (_top_height(collision_shapes(spec), c[:, 0] * MM, c[:, 1] * MM) / MM).max())
    assert abs(apex) < 1e-6
    rms = float(np.sqrt(np.mean((top - intended) ** 2)))
    limit = {"wave": 0.06, "dome": 0.12}.get(g.profile, 0.02)
    assert rms < limit, f"{name}: collision face RMS {rms:.3f} mm from the intended face"


def test_flat_and_split4_are_one_physical_pad_in_two_representations():
    a, b = CATALOG["flat"], CATALOG["split4"]
    assert a.geometry == b.geometry and a.collision != b.collision
    assert len(collision_shapes(a)) == 1 and len(collision_shapes(b)) == 4


def test_a_representation_that_cannot_stand_for_the_profile_is_refused():
    with pytest.raises(ValueError):
        PadSpec("x", PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=4), CollisionSpec("hull"))
    with pytest.raises(ValueError):
        PadSpec("x", PadGeometry("ellipse", ellipse_mm=3.0), CollisionSpec("hull"))  # below the thickness


@pytest.mark.parametrize("name", sorted(CATALOG))
def test_a_spec_survives_its_json_form(name):
    spec = CATALOG[name]
    assert PadSpec.from_dict(spec.to_dict()) == spec


@pytest.mark.parametrize("arr,base", [("staggered", 0.0), ("grid", 3.2), ("staggered", 4.8)])
def test_curved_and_staggered_bumps_stay_inside_and_follow_their_face(arr, base):
    g = PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=4.0, bump_grid_mm=(-18.0, 18.0, -8.0, 8.0),
                    arrangement=arr, base_ellipse_mm=base)
    spec = PadSpec("cand", g, CollisionSpec("primitive_array"))
    shapes = collision_shapes(spec); T = 4 * MM
    for s in shapes:
        if s.kind == "sphere":
            lo, hi = np.array(s.pos) - s.size[0], np.array(s.pos) + s.size[0]
        elif s.kind == "box":
            lo, hi = np.array(s.pos) - s.size, np.array(s.pos) + s.size
        else:
            lo, hi = (s.vertices + s.pos).min(0), (s.vertices + s.pos).max(0)
        if s.kind == "sphere":
            hi[2] = min(hi[2], 0.0); lo[2] = max(lo[2], -T)
        assert hi[2] <= 1e-9 and lo[2] >= -T - 1e-9 and abs(lo[0]) <= 20 * MM + 1e-9 and abs(lo[1]) <= 9.5 * MM + 1e-9
    xs = np.linspace(-0.45 * 40, 0.45 * 40, 151); ys = np.linspace(-0.45 * 19, 0.45 * 19, 71); X, Y = np.meshgrid(xs, ys)
    top = _top_height(shapes, X * MM, Y * MM) / MM
    assert np.sqrt(np.mean((top - face_height(g, X, Y)) ** 2)) < 0.06
