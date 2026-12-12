"""Discrete normal contact springs and their generalized stiffness (SiT Study 0 §7b).

Model: contacts i at pad-frame points (x_i, y_i) [m], parallel normals +z, stiffness k_i [N/m], independent, unilateral
f_i = k_i [delta_i]_+. With u = (d, alpha_x, alpha_y) (approach into the pad; small rotations of the indenter about x and
y through o) the compression is delta_i = b_i . u with b_i = (1, -(y_i - y_o), (x_i - x_o)).

Moments about o of the vertical contact forces on the indenter: M_x = sum (y_i - y_o) f_i, M_y = -sum (x_i - x_o) f_i.
The generalized force conjugate to u is G = sum_i f_i b_i = (F_z, -M_x, -M_y), and for a fixed active set dG/du = K = sum_i k_i b_i b_i^T (symmetric, positive semidefinite).
K[1,1] = sum k (y - y_o)^2 = -dM_x/dalpha_x: the restoring stiffness against tilt about x.

At fixed preload F_z (d free), the rotational stiffness is the Schur complement of K_dd:
K_rot = K_aa - K_ad K_dd^-1 K_da = sum k_i (r_i - r_bar)(r_i - r_bar)^T in the rotated coordinates, the stiffness-weighted
spatial covariance of the contact locations (r = (-y, x)); independent of o.
"""

from __future__ import annotations

import numpy as np


def b_vectors(xy: np.ndarray, o=(0.0, 0.0)) -> np.ndarray:
    xy = np.atleast_2d(np.asarray(xy, float))
    return np.column_stack([np.ones(len(xy)), -(xy[:, 1] - o[1]), xy[:, 0] - o[0]])


def stiffness(xy, k, o=(0.0, 0.0), active=None) -> np.ndarray:
    """K = sum_i k_i b_i b_i^T over the active contacts (default: all)."""
    b = b_vectors(xy, o); k = np.broadcast_to(np.asarray(k, float), (len(b),))
    if active is not None:
        b, k = b[active], k[active]
    return (b * k[:, None]).T @ b


def schur_rotational(K: np.ndarray) -> np.ndarray:
    """Rotational stiffness at fixed preload: K_aa - K_ad K_dd^-1 K_da (2 x 2)."""
    return K[1:, 1:] - np.outer(K[1:, 0], K[0, 1:]) / K[0, 0]


def spatial_moments(xy, k):
    """Zeroth (sum k), first (stiffness-weighted centroid) and second (covariance) moments of the contact set."""
    xy = np.atleast_2d(np.asarray(xy, float)); k = np.broadcast_to(np.asarray(k, float), (len(xy),))
    K0 = k.sum(); c = (k[:, None] * xy).sum(0) / K0
    d = xy - c
    return K0, c, (k[:, None, None] * d[:, :, None] * d[:, None, :]).sum(0)


def respond(xy, k, u, o=(0.0, 0.0)):
    """Unilateral response at u = (d, ax, ay): forces f_i, active mask, and (F_z, M_x, M_y) about o."""
    b = b_vectors(xy, o); k = np.broadcast_to(np.asarray(k, float), (len(b),))
    delta = b @ np.asarray(u, float); f = k * np.clip(delta, 0, None)
    xy = np.atleast_2d(np.asarray(xy, float))
    return f, delta > 0, np.array([f.sum(), ((xy[:, 1] - o[1]) * f).sum(), -((xy[:, 0] - o[0]) * f).sum()])


def preload_equilibrium(xy, k, F, alpha=(0.0, 0.0), o=(0.0, 0.0)):
    """The approach d giving total normal force F at fixed tilt alpha (piecewise-linear, solved exactly by sorting)."""
    b = b_vectors(xy, o); k = np.broadcast_to(np.asarray(k, float), (len(b),))
    off = b[:, 1:] @ np.asarray(alpha, float)  # delta_i = d + off_i
    order = np.argsort(-off)  # contacts activate in order of decreasing off
    ks = k[order]; os_ = off[order]
    csum_k = np.cumsum(ks); csum_ko = np.cumsum(ks * os_)
    for j in range(len(ks)):
        d = (F - csum_ko[j]) / csum_k[j]  # all of 0..j active
        nxt = -os_[j + 1] if j + 1 < len(ks) else np.inf
        if d + os_[j] >= 0 and d <= nxt + 1e-15:
            return d
    return (F - csum_ko[-1]) / csum_k[-1]


def two_point_matching(L: float) -> float:
    """Half-spacing a of two equal springs that reproduce a uniform strip's normal and rotational stiffness:
    a = L / (2 sqrt 3) (the 2-point Gauss–Legendre nodes on [-L/2, L/2])."""
    return L / (2.0 * np.sqrt(3.0))
