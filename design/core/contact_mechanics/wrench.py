"""Common wrench measurands for every model (analytical, MuJoCo, Drake), so CoP and moments mean the same thing.

Input: a contact set as points p_i [m], forces f_i on the object [N] (world), optional torques tau_i [N m].
Reference: one point o (here: the pad's top under the object's nominal centre) and the pad-top plane z = z_ref.

- ``total_wrench``: F = sum f_i, M_o = sum (p_i - o) x f_i + tau_i.
- ``cop_vertical``: the vertical-force-weighted centre, sum f_z,i (x_i, y_i) / sum f_z,i — where the vertical load acts.
- ``line_of_action``: where the resultant (F, M_o) crosses the plane z = z_ref: the point p with
  M_o = (p - o) x F + M_axial, solved in the plane; differs from ``cop_vertical`` when forces are inclined or torques
  are present.
For a distributed traction field, pass its quadrature points and their force contributions.

Rotational stiffness: ``secant_stiffness`` is the finite-angle effective stiffness (M(-a) - M(+a)) / 2a; it equals the
infinitesimal stiffness only if the active set does not change within +-a (no lift-off), which callers must check.
"""

from __future__ import annotations

import numpy as np


def total_wrench(points, forces, torques=None, o=(0.0, 0.0, 0.0)):
    p = np.atleast_2d(np.asarray(points, float)); f = np.atleast_2d(np.asarray(forces, float))
    M = np.cross(p - np.asarray(o, float), f).sum(0)
    if torques is not None:
        M = M + np.atleast_2d(np.asarray(torques, float)).sum(0)
    return f.sum(0), M


def cop_vertical(points, forces):
    p = np.atleast_2d(np.asarray(points, float)); fz = np.atleast_2d(np.asarray(forces, float))[:, 2]
    s = fz.sum()
    return (fz[:, None] * p[:, :2]).sum(0) / s if abs(s) > 1e-12 else np.array([np.nan, np.nan])


def line_of_action(F, M, o=(0.0, 0.0, 0.0), z_ref=0.0):
    """Point (x, y) in the plane z = z_ref through which the resultant force acts (the axial couple removed)."""
    F = np.asarray(F, float); M = np.asarray(M, float); o = np.asarray(o, float)
    if abs(F[2]) < 1e-12:
        return np.array([np.nan, np.nan])
    # (p - o) x F = M_perp with p = (x, y, z_ref): solve the x and y components of the moment equation
    dz = z_ref - o[2]
    # (dx, dy, dz) x F = (dy Fz - dz Fy, dz Fx - dx Fz, dx Fy - dy Fx)
    dy = (M[0] + dz * F[1]) / F[2]
    dx = (dz * F[0] - M[1]) / F[2]
    return np.array([o[0] + dx, o[1] + dy])


def secant_stiffness(M_minus, M_plus, a_rad):
    """Finite-angle effective rotational stiffness -(dM/dtheta) from moments at -a and +a."""
    return (M_minus - M_plus) / (2.0 * a_rad)
