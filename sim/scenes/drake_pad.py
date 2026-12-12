"""Place a pad spec's collision shapes in a Drake plant (hydroelastic or point), as ``newton_pad`` does for Newton.

Each shape is its own compliant hydroelastic geometry, as in the Newton hydroelastic scenes (one SDF per shape), so the
two implementations compare on the same representation. Drake's compliant pressure field rises from 0 at a shape's
surface to its modulus E at the shape's deepest interior point; a pressure-per-depth stiffness ``k`` (Pa/m, Newton's
``kh``) therefore maps to E = k * h, with h the shape's inscribed depth (box: smallest half extent; sphere: radius;
convex hull: the largest inscribed sphere's radius). This is the linear reading of the field near the surface; it is
a modelling choice of the comparison, recorded with the results.
"""

from __future__ import annotations

import os

import numpy as np
from scipy.optimize import linprog
from scipy.spatial import ConvexHull

import scenes  # noqa: F401
from core.contact_surface import PadSpec, collision_shapes


def inscribed_depth(vertices: np.ndarray) -> float:
    """Radius of the largest sphere inside a convex hull (Chebyshev centre)."""
    eq = ConvexHull(vertices).equations  # n . x + b <= 0 inside, |n| = 1
    A = np.hstack([eq[:, :3], np.ones((len(eq), 1))]); b = -eq[:, 3]
    r = linprog(c=[0, 0, 0, -1], A_ub=A, b_ub=b, bounds=[(None, None)] * 3 + [(0, None)])
    return float(r.x[3])


def shape_depth(s) -> float:
    if s.kind == "box":
        return float(min(s.size))
    if s.kind == "sphere":
        return float(s.size[0])
    return inscribed_depth(np.asarray(s.vertices))


def add_pad_shapes(plant, body, spec: PadSpec, X_body_pad, contact: str, k_pad: float, mu: float,
                   resolution_hint: float = 5e-4, point_stiffness: float = 1e5) -> list:
    """Register the pad's shapes on ``body`` (``plant.world_body()`` for a fixed pad) at ``X_body_pad``. ``contact``:
    ``hydro`` (compliant, E = k_pad * depth per shape) or ``point``. Returns the geometry ids."""
    from pydrake.geometry import (AddCompliantHydroelasticProperties, AddContactMaterial, Box, Convex,
                                  ProximityProperties, Sphere)
    from pydrake.math import RigidTransform, RotationMatrix
    from pydrake.common.eigen_geometry import Quaternion
    from pydrake.multibody.plant import CoulombFriction

    ids = []
    for i, s in enumerate(collision_shapes(spec)):
        X = X_body_pad @ RigidTransform(RotationMatrix(Quaternion(np.asarray(s.quat, float))), np.asarray(s.pos, float))
        if s.kind == "box":
            shape = Box(*(2 * np.asarray(s.size)))
        elif s.kind == "sphere":
            shape = Sphere(s.size[0])
        else:
            shape = Convex(np.asfortranarray(np.asarray(s.vertices, float).T), f"{spec.pad_id}_hull_{i}")
        pr = ProximityProperties()
        if contact == "hydro":
            AddCompliantHydroelasticProperties(resolution_hint=resolution_hint, hydroelastic_modulus=k_pad * shape_depth(s),
                                               properties=pr)
            hc = os.environ.get("SIT_DRAKE_HC_DISSIPATION")  # Study 5 probe: Hunt-Crossley dissipation [s/m]; unset = Drake's default
            AddContactMaterial(friction=CoulombFriction(mu, mu), properties=pr, **({"dissipation": float(hc)} if hc else {}))
        else:
            AddContactMaterial(point_stiffness=point_stiffness, friction=CoulombFriction(mu, mu), properties=pr)
        ids.append(plant.RegisterCollisionGeometry(body, X, shape, f"{spec.pad_id}_pad_{i}", pr))
    return ids
