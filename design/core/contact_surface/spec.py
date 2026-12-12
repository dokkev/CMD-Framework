"""Pad specification: physical geometry and collision representation, kept apart."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

PROFILES = ("flat", "crown", "dome", "ellipse", "wave", "bump")
REPRESENTATIONS = ("box", "hull", "split_box", "hull_array", "primitive_array", "sphere_hull_array")
VALID = {  # which collision representations can stand for which physical profile
    "flat": ("box", "hull", "split_box"),
    "crown": ("hull",),
    "dome": ("hull",),
    "ellipse": ("hull",),
    "wave": ("hull_array",),
    "bump": ("primitive_array", "sphere_hull_array"),
}


@dataclass(frozen=True)
class PadGeometry:
    """The physical pad (mm).

    profile:
      ``flat``     a flat face;
      ``crown``    a circular arc of sagitta ``crown_mm`` along the length, or across the width with ``across_width``;
      ``dome``     the sum of a crown of ``crown_mm`` along the length and ``crown_wid_mm`` across the width;
      ``ellipse``  a half-ellipse of height ``ellipse_mm`` across the width (``across_width``) or along the length,
                   truncated at the thickness (``ellipse_mm`` = thickness: the full half-ellipse, a finger's section);
      ``wave``     ``2 amp max(0, sin sin)`` crests of wavelength ``wavelength_mm`` on cells fitted to the pad
                   (relief ``2 amp``), flat at trough level between them;
      ``bump``     spherical bumps of ``bump_radius_mm`` standing ``relief_mm`` proud of a flat base, on a square grid of
                   ``pitch_mm`` (``bump_grid_mm``: the grid's x and y ranges, inclusive).
    """

    profile: str
    length_mm: float = 40.0
    width_mm: float = 19.0
    thickness_mm: float = 4.0
    crown_mm: float = 0.0
    crown_wid_mm: float = 0.0
    across_width: bool = False
    ellipse_mm: float = 0.0
    wavelength_mm: float = 0.0
    amplitude_mm: float = 0.0
    bump_radius_mm: float = 0.0
    relief_mm: float = 0.0
    pitch_mm: float = 0.0
    bump_grid_mm: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    arrangement: str = "grid"
    """Bump layout: ``grid`` (rows and columns at ``pitch_mm``), ``staggered`` (every other row along y shifted by
    half a pitch along x) or ``explicit`` (the centres in ``bump_centres_mm``; ``pitch_mm`` is then the nominal
    spacing, a descriptor only; SiT Study 3 arrangements)."""
    bump_centres_mm: tuple[tuple[float, float], ...] = ()
    base_ellipse_mm: float = 0.0
    """Bumps on a curved base: the bump apexes follow a half-ellipse across the width of this height (truncated at the
    base's thickness), the base relief_mm below it; 0: a flat base (apexes at z = 0)."""

    def __post_init__(self) -> None:
        if self.profile not in PROFILES:
            raise ValueError(f"unknown profile {self.profile!r}; one of {PROFILES}")
        if min(self.length_mm, self.width_mm, self.thickness_mm) <= 0:
            raise ValueError("length, width and thickness must be positive")
        if self.profile == "crown" and not 0 < self.crown_mm < self.thickness_mm:
            raise ValueError("a crown needs 0 < crown_mm < thickness_mm")
        if self.profile == "dome" and not (self.crown_mm > 0 and self.crown_wid_mm > 0 and self.crown_mm + self.crown_wid_mm < self.thickness_mm):
            raise ValueError("a dome needs both crowns positive and their sum below the thickness")
        if self.profile == "ellipse" and self.ellipse_mm < self.thickness_mm - 1e-9:
            raise ValueError("ellipse_mm must be at least the thickness")
        if self.profile == "wave" and not (self.wavelength_mm > 0 and 0 < 2 * self.amplitude_mm < self.thickness_mm):
            raise ValueError("a wave needs a wavelength and a relief 2 amp below the thickness")
        if self.arrangement not in ("grid", "staggered", "explicit"):
            raise ValueError("arrangement is grid, staggered or explicit")
        if (self.arrangement == "explicit") != bool(self.bump_centres_mm):
            raise ValueError("explicit bump centres go with arrangement='explicit' and only with it")
        if self.base_ellipse_mm and self.base_ellipse_mm < self.thickness_mm - self.relief_mm - 1e-9:
            raise ValueError("a curved bump base needs base_ellipse_mm >= thickness - relief (C's or F's half-ellipse)")
        if self.profile == "bump" and not (self.bump_radius_mm > 0 and 0 < self.relief_mm <= self.bump_radius_mm < self.thickness_mm and self.pitch_mm > 0):
            raise ValueError("bumps need 0 < relief <= radius < thickness and a pitch")


@dataclass(frozen=True)
class CollisionSpec:
    """How a simulator represents the pad.

    representation: ``box`` | ``hull`` | ``split_box`` | ``hull_array`` | ``primitive_array`` | ``sphere_hull_array`` (the
    bump array with each sphere a convex mesh of ``segments`` longitudes, vertices on the sphere: same centres, radius,
    base; SiT Study 2 Experiment E3, sphere primitive vs mesh).
    segments: chords of an arc or ellipse section (hull); dome_grid: face vertices of a dome (hull, and the crests of a
    wave's hull array); n_split: colliders of a split box (along the length).
    """

    representation: str
    segments: int = 16
    dome_grid: tuple[int, int] = (11, 5)
    n_split: int = 1


@dataclass(frozen=True)
class PadSpec:
    pad_id: str
    geometry: PadGeometry
    collision: CollisionSpec

    def __post_init__(self) -> None:
        if self.collision.representation not in REPRESENTATIONS:
            raise ValueError(f"unknown representation {self.collision.representation!r}")
        if self.collision.representation not in VALID[self.geometry.profile]:
            raise ValueError(f"{self.collision.representation!r} cannot represent a {self.geometry.profile!r} pad")

    def to_dict(self) -> dict:
        return {"pad_id": self.pad_id, "geometry": asdict(self.geometry), "collision": asdict(self.collision)}

    @classmethod
    def from_dict(cls, d: dict) -> PadSpec:
        g = dict(d["geometry"]); c = dict(d["collision"])
        g["bump_grid_mm"] = tuple(g.get("bump_grid_mm", (0, 0, 0, 0))); c["dome_grid"] = tuple(c.get("dome_grid", (11, 5)))
        g["bump_centres_mm"] = tuple(tuple(p) for p in g.get("bump_centres_mm", ()))
        return cls(d["pad_id"], PadGeometry(**g), CollisionSpec(**c))


@dataclass(frozen=True)
class Shape:
    """One collision primitive in the pad frame (m). kind: ``box`` (size = half extents), ``sphere`` (size = (radius,)),
    ``hull`` (vertices in the shape frame). quat is (w, x, y, z)."""

    kind: str
    pos: tuple[float, float, float]
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    size: tuple[float, ...] = ()
    vertices: np.ndarray | None = field(default=None, compare=False)
