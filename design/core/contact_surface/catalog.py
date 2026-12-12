"""Named pads of the SiT studies, all on the 40 x 19 x 4 mm coupon envelope.

C, F, W, bump, flat and split4 are SiT Study 2's morphologies (``report/SiT/study2/formulation.md``). flat and split4
share one physical geometry and differ only in collision representation. The A5 profiles (crowns, domes) keep the
names the curvature sweep used.
"""

from __future__ import annotations

from dataclasses import replace

from core.contact_surface import arrangements as _arr
from core.contact_surface.spec import CollisionSpec, PadGeometry, PadSpec

HULL = CollisionSpec("hull")
DOME_HULL = CollisionSpec("hull", dome_grid=(11, 5))

CATALOG_S6_GEOM = PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=6.0, bump_grid_mm=(-18.0, 18.0, -6.0, 6.0), arrangement="staggered")  # one physical S6, several collision representations

CATALOG: dict[str, PadSpec] = {
    "C": PadSpec("C", PadGeometry("ellipse", ellipse_mm=4.0, across_width=True), HULL),
    "F": PadSpec("F", PadGeometry("ellipse", ellipse_mm=6.0, across_width=True), HULL),
    "W": PadSpec("W", PadGeometry("wave", wavelength_mm=8.0, amplitude_mm=0.4), CollisionSpec("hull_array", dome_grid=(5, 5))),
    "bump": PadSpec("bump", PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=4.0, bump_grid_mm=(-18.0, 18.0, -8.0, 8.0)), CollisionSpec("primitive_array")),
    # SiT Study 2 Experiment A candidates (experimental/study2_expA.md)
    "bump_s6": PadSpec("bump_s6", CATALOG_S6_GEOM, CollisionSpec("primitive_array")),
    "bump_s6_mesh16": PadSpec("bump_s6_mesh16", CATALOG_S6_GEOM, CollisionSpec("sphere_hull_array", segments=16)),  # E3: S6, spheres as meshes
    "bump_s6_mesh32": PadSpec("bump_s6_mesh32", CATALOG_S6_GEOM, CollisionSpec("sphere_hull_array", segments=32)),  # E3: S6, spheres as meshes
    "bump_c6": PadSpec("bump_c6", PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=6.0, bump_grid_mm=(-18.0, 18.0, -6.0, 6.0), base_ellipse_mm=3.2), CollisionSpec("primitive_array")),
    "bump_p8": PadSpec("bump_p8", PadGeometry("bump", bump_radius_mm=1.5, relief_mm=0.8, pitch_mm=8.0, bump_grid_mm=(-16.0, 16.0, -8.0, 8.0)), CollisionSpec("primitive_array")),
    # SiT Study 3 arrangements at S6's budget (20 bumps, R 1.5, relief 0.8; core.contact_surface.arrangements)
    **{f"s3_{k}": replace(_arr.spec(k), pad_id=f"s3_{k}") for k in ("grid", "rotated", "jitter", "halton", "edge")},
    "s6_edgerow": replace(_arr.spec("s6_edgerow", n=0), pad_id="s6_edgerow"),  # Study 4B redesign (U1)
    "flat": PadSpec("flat", PadGeometry("flat"), CollisionSpec("box")),
    "flat_hull": PadSpec("flat_hull", PadGeometry("flat"), HULL),
    "split4": PadSpec("split4", PadGeometry("flat"), CollisionSpec("split_box", n_split=4)),
    "transverse 0.5": PadSpec("transverse 0.5", PadGeometry("crown", crown_mm=0.5, across_width=True), HULL),
    "transverse 1": PadSpec("transverse 1", PadGeometry("crown", crown_mm=1.0, across_width=True), HULL),
    "transverse 2": PadSpec("transverse 2", PadGeometry("crown", crown_mm=2.0, across_width=True), HULL),
    "transverse 3": PadSpec("transverse 3", PadGeometry("crown", crown_mm=3.0, across_width=True), HULL),
    "longitudinal 1": PadSpec("longitudinal 1", PadGeometry("crown", crown_mm=1.0), HULL),
    "longitudinal 3": PadSpec("longitudinal 3", PadGeometry("crown", crown_mm=3.0), HULL),
    "dome 0.5x0.5": PadSpec("dome 0.5x0.5", PadGeometry("dome", crown_mm=0.5, crown_wid_mm=0.5), DOME_HULL),
    "dome 1x1": PadSpec("dome 1x1", PadGeometry("dome", crown_mm=1.0, crown_wid_mm=1.0), DOME_HULL),
    "dome 1.5x1.5": PadSpec("dome 1.5x1.5", PadGeometry("dome", crown_mm=1.5, crown_wid_mm=1.5), DOME_HULL),
    "ellipsoidal 0.5x2": PadSpec("ellipsoidal 0.5x2", PadGeometry("dome", crown_mm=0.5, crown_wid_mm=2.0), DOME_HULL),
}


def pad(name: str) -> PadSpec:
    return CATALOG[name]
