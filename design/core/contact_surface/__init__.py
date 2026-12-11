"""The contact surface of a pad: its physical geometry and its collision representations.

A pad is a physical design element of the hand, so its geometry is owned here (``design/``), not by a simulator.
Two things are kept apart, because they need not agree (SiT Study 2):

- :class:`PadGeometry` — the physical pad: footprint, thickness, and the contact-face profile (flat, crowned, dome,
  half-ellipse, rounded flat, sine wave, bumps). :func:`face_height` gives the intended surface.
- :class:`CollisionSpec` — how a simulator is to represent it: one box, one convex hull, a box split into colliders,
  a base box with an array of hulls, or a base box with an array of sphere primitives, and their discretization.

:func:`collision_shapes` turns a :class:`PadSpec` into a list of :class:`Shape` (box, sphere, convex hull) in the pad
frame; every exporter (MJCF, Newton, URDF, USD) places those shapes and adds nothing of its own. Contact stiffness,
damping, solver friction, gap, margin and multi-CCD are simulation properties and live in ``sim/``.

Pad frame: ``x`` along the pad's length (the finger), ``y`` across its width, ``z`` the contact normal; the contact
face's highest point at ``z = 0``, the mounting face at ``z = -thickness``. Lengths in the spec are mm, shapes are in m.
Nothing here imports a simulator.
"""

from core.contact_surface.spec import CollisionSpec, PadGeometry, PadSpec, Shape
from core.contact_surface.surface import face_height
from core.contact_surface.collision import collision_shapes
from core.contact_surface.catalog import CATALOG, pad

__all__ = ["CATALOG", "CollisionSpec", "PadGeometry", "PadSpec", "Shape", "collision_shapes", "face_height", "pad"]
