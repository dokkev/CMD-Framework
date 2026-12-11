"""The CoDe linkage's joint view: the crossed four-bar posed by the distal
flexion, the PIP servo on ``A'``, the pads on their links
(``core.morphology.mechanism.linkage``)."""

from __future__ import annotations

import math

import numpy as np

from core.morphology.mechanism.linkage.design import decode
from core.morphology.mechanism.linkage.motion import MotionSettings, _gaps, arc_points
from core.morphology.mechanism.linkage.packaging import (
    distal_pad_polygon,
    pip_footprint,
    proximal_pad_polygon,
)
from visualize import sketch
from visualize.finger import solid
from visualize.finger.view import KinematicJoint


class FourBarView(KinematicJoint):
    """The linkage's ``Finger`` (its joint a ``FourBar``) and its packaging."""

    def __init__(self, finger, packaging, bar_width_mm: float = 0.0,
                 bar_sagittas_mm: tuple[float, float] = (0.0, 0.0), driver_servo_mm: float = math.nan) -> None:
        super().__init__(finger)
        self.packaging = packaging
        self.bar_width_mm = bar_width_mm
        self.bar_sagittas_mm = bar_sagittas_mm
        self.driver_servo_mm = driver_servo_mm

    @classmethod
    def load(cls, config, x) -> "FourBarView":
        finger = decode(x, config.link_length_resolution_mm)
        width = getattr(config, "linkage_occlusion_width_mm", 0.0) if getattr(
            config, "include_linkage_occlusion", False) else 0.0
        if width > 0.0 or getattr(config, "linkage_bar_sagitta_max_mm", 0.0) > 0.0 \
                or getattr(config.packaging, "driver_link_servo_check", False):
            from core.optimization.linkage.evaluate import evaluate  # the bars' bows are the evaluation's

            found = evaluate(finger, config)
            return cls(finger, config.packaging, width, found.bar_sagittas_mm, found.driver_link_servo_mm)
        return cls(finger, config.packaging)

    @property
    def state(self):
        return self.finger

    def margins(self, phi_deg) -> dict[tuple[str, str], np.ndarray]:
        """Every pair the evaluation checks (``motion._gaps``): the pads, and
        the pins against the PIP servo and each other where checked."""

        s = self.sweep(phi_deg)
        settings = MotionSettings(step_rad=math.radians(1.0), transmission_angle_range_rad=(0.0, math.pi))
        return _gaps(self.finger, self.packaging, settings, s.b, s.bp, s.tip)

    def distal_pad(self, phi_deg: float) -> np.ndarray:
        s = self.sweep([phi_deg])
        return distal_pad_polygon(self.finger, self.packaging, s.b, s.tip)[0]

    def proximal_pad(self) -> np.ndarray:
        return proximal_pad_polygon(self.finger, self.packaging)

    def draw_sketch(self, axis, phi_deg: float, hit: set[str]) -> None:
        s = self.sweep([phi_deg])
        b, c, bp = s.b[0], s.tip[0], s.bp[0]
        joint = self.finger.joint
        o, a, ap = (0.0, 0.0), joint.a.array, joint.ap.array
        if self.packaging.pip_servo_body:  # the idealized CFL has none
            sketch.servo(axis, pip_footprint(self.packaging, self.finger).outline)
        # Each rigid body with its pad's inner end: A'' (on O-A) with O, A and A';
        # B'' (on B-C) with B, B' and C, drawn as its outline B''-B'-C (B lies on B''-C, so no inner B-B' bar).
        # A-B' black, the driver A'-B grey.
        app, bpp = self.finger.proximal_end.array, self.distal_start(phi_deg)
        sketch.body_links(axis, proximal=[(o, a), (o, app), (app, a), (app, ap), (o, ap)],
                          distal=[(bpp, bp, c, bpp)], black=[(a, bp)], gray=[(ap, b)])
        sketch.nodes(axis, a, b, bp)  # pivots
        sketch.corners(axis, c, app, bpp)
        sketch.active(axis, o, ap)

    def status(self, phi_deg: float) -> list[str]:
        s = self.sweep([phi_deg])
        # The transmission angle is at the joint the driven link does not touch.
        lines = [f"transmission at B' {np.degrees(s.margin_at_bp_rad[0]):3.0f}°  "
                 f"limit position at B {np.degrees(s.margin_at_b_rad[0]):3.0f}°"]
        if any(self.bar_sagittas_mm) or self.bar_width_mm > 0.0:
            servo = "" if math.isnan(self.driver_servo_mm) else f"  A-B' to servo {self.driver_servo_mm:.1f} mm"
            lines.append(f"bow A-B' {self.bar_sagittas_mm[0]:+.0f}  A'-B {self.bar_sagittas_mm[1]:+.0f} mm{servo}")
        return lines

    def draw_solid(self, axis, phi_deg: float, hit: set[str]) -> None:
        """As ``visualize.animate`` draws it: the bars ``O-A-A'`` red, ``A-B'``
        black, ``A'-B`` grey, ``B'-B-C`` blue; each pin's clearance circle,
        dashed ``A``'s, ``B'``'s and ``B``'s grown by the body clearance;
        ``A''`` on ``O-A`` and ``B''`` on ``B-C``, dashed to the joints of
        their rigid bodies (``A``, ``A'``; ``B``, ``B'``)."""

        s = self.sweep([phi_deg])
        b, c, bp = s.b[0], s.tip[0], s.bp[0]
        joint, packaging = self.finger.joint, self.packaging
        o, a, ap = np.zeros(2), joint.a.array, joint.ap.array
        if packaging.pip_servo_body:  # the idealized CFL has none
            solid.servo(axis, pip_footprint(packaging, self.finger).outline, "proximal", "pip_servo" in hit)
        grown = 0.0
        for name, center, group in (("a", a, "proximal"), ("ap", ap, "proximal"), ("bp", bp, "distal"),
                                    ("b", b, "distal")):
            radius = packaging.pivot_radius_mm(name)
            solid.pin(axis, center, radius, group, f"{name}_pin" in hit, None if name == "ap" else radius + grown)
        solid.link(axis, (o, a, ap, o), solid.RED)
        solid.link(axis, (bp, b, c, bp), solid.BLUE)
        # The crossing bars, each an arc of its bow (and its width, when it hides the faces).
        for start, end, bow, color in ((a, bp, self.bar_sagittas_mm[0], solid.BLACK),
                                       (ap, b, self.bar_sagittas_mm[1], solid.GRAY)):
            points = arc_points(start, end, bow, 16)
            if self.bar_width_mm > 0.0:
                solid.band(axis, points, self.bar_width_mm, color)
            solid.link(axis, points, color, zorder=3)
        # A'' and B'' on their link lines (O-A, B-C), dashed to the joints of the
        # same rigid body: A'' to A and A', B'' to B and B'.
        app, bpp = self.finger.proximal_end.array, self.distal_start(phi_deg)
        for end, joints, color in ((app, (a, ap), solid.RED), (bpp, (b, bp), solid.BLUE)):
            for joint_point in joints:
                solid.link(axis, (joint_point, end), color, width=1.4, zorder=1.8, dashed=True)
        red, blue, gray, yellow = solid.RED, solid.BLUE, solid.GRAY, solid.YELLOW
        solid.point(axis, o, yellow, red, "$O$", offset=(-12, 12))
        solid.point(axis, a, red, solid.BLACK, "$A$", red)
        solid.point(axis, ap, yellow, gray, "$A'$", red, (0, 15))
        solid.point(axis, bp, blue, solid.BLACK, "$B'$", blue, (0, 15))
        solid.point(axis, b, blue, gray, "$B$", blue)
        solid.point(axis, c, blue, blue, "$C$", offset=(12, -12))
        solid.point(axis, app, red, red, "$A''$", size=6)
        solid.point(axis, bpp, blue, blue, "$B''$", offset=(-14, -14), size=6)


__all__ = ["FourBarView"]
