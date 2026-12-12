"""A coupon scene: one pad on its backing, one object, a fixture. It references a pad spec; it does not copy a hand."""

from __future__ import annotations

from dataclasses import dataclass, field

import scenes  # noqa: F401  (puts design/ on the path)
from core.contact_surface import PadSpec, pad

from scenes.physics import TRAINING, ContactModel

MM = 1e-3


@dataclass(frozen=True)
class ObjectSpec:
    """kind: sphere (size = (R,)), cylinder (size = (R, half length), axis along y before yaw), box (half extents).
    Mass 30 g by default; inertia None = the solid's own."""

    kind: str = "sphere"
    size: tuple[float, ...] = (10 * MM,)
    mass: float = 0.030
    inertia: tuple[float, float, float] | None = None
    yaw_deg: float = 0.0
    tilt_deg: float = 0.0
    """Rotation about the pad's length axis (x), applied after ``yaw_deg`` (as the Newton scenes' ``tilt_deg``)."""
    gap_above: float = 0.3 * MM

    def bottom_offset(self) -> float:
        """Height of the object's centre above its lowest point."""
        return self.size[0] if self.kind in ("sphere", "cylinder") else self.size[2]


@dataclass(frozen=True)
class CouponScene:
    """fixture: ``free`` (a free body), ``slides`` (x, y, z slide joints; no rotation: a held indenter), ``z_only``
    (pose fixed but for the height: a controlled pose sweep),
    ``prescribed_x`` (x driven by a velocity actuator, z free; no y or rotation: sliding), ``prescribed_x_roll`` (the same
    with rotation about y free: rolling of a cylinder lying along y)."""

    pad: PadSpec = field(default_factory=lambda: pad("flat"))
    obj: ObjectSpec = field(default_factory=ObjectSpec)
    fixture: str = "slides"
    narrow_backing: bool = True
    backing_thickness: float = 10 * MM
    obj_xy: tuple[float, float] = (0.0, 0.0)
    obj_z: float | None = None
    """The object's centre height above the pad's top; None: resting ``gap_above`` over it (untilted)."""
    physics: ContactModel = TRAINING
    actuator_kv: float = 3000.0
    opposing: bool = False
    """A second, identical pad facing down from ``top_z`` (its face's height), on a body with x driven (position
    actuator ``top_px``, ``top_kp`` / ``top_kv``; a stiff velocity actuator launched the held object, S2-24) and z (joint ``top_z``, positive down: the body is turned 180 deg about x) loaded by the
    experiment."""
    top_z: float = 0.0
    top_mass: float = 0.05
    top_kp: float = 2000.0
    top_kv: float = 60.0

    def backing_half_extents(self) -> tuple[float, float, float]:
        g = self.pad.geometry
        hx, hy = (g.length_mm * MM / 2, g.width_mm * MM / 2) if self.narrow_backing else (0.03, 0.02)
        return hx, hy, self.backing_thickness / 2

    def backing_centre_z(self) -> float:
        return -self.pad.geometry.thickness_mm * MM - self.backing_thickness / 2
