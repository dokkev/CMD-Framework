"""Continuous reference: a unilateral elastic (Winkler) foundation on the pad's physical face (SiT Study 0 §7b).

Assumptions (stated, not a constitutive model of an elastomer): local pressure p = k_a [delta]_+ with k_a [Pa/m] the
foundation stiffness per unit area; no coupling between neighbouring points; compression measured along z (the pad's
mounting normal), valid for small surface slopes; the indenter rigid; small rotations. Traction is normal to the
pad's face (``normals=True``, area measured on the face) or vertical on the projected area (``normals=False``,
default; the two agree on flat faces). Friction is not in the response (see ``capability``).

Geometry: the pad's face from the SSoT (``core.contact_surface.face_height``, top at z = 0) over its footprint;
indenters (pad frame, m): ``Block(hx, hy)`` (flat face), ``Cylinder(R, half_length, axis)`` with its axis along "x"
or "y", ``Sphere(R)``; centred at o = (x_o, y_o). Pose u = (d, alpha_x, alpha_y): the indenter's lowest point
reaches z = -d (approach), then small rotations about x and y through o.
Compression: delta(x, y) = h(x, y) + d - s(x, y) - alpha_x (y - y_o) + alpha_y (x - x_o), with s the indenter's
height above its lowest point (inf outside its footprint).
Generalized force conjugate to u: G = (F_z, -M_x, -M_y), M about o; stiffness K = dG/du.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import brentq

from core.contact_surface import PadGeometry, face_height

MM = 1e-3


@dataclass(frozen=True)
class Block:
    hx: float
    hy: float

    def s(self, X, Y):
        return np.where((np.abs(X) <= self.hx) & (np.abs(Y) <= self.hy), 0.0, np.inf)


@dataclass(frozen=True)
class Cylinder:
    R: float
    half_length: float
    axis: str = "y"

    def s(self, X, Y):
        u, w = (X, Y) if self.axis == "y" else (Y, X)  # u across the axis, w along it
        inside = (np.abs(u) < self.R) & (np.abs(w) <= self.half_length)
        return np.where(inside, self.R - np.sqrt(np.clip(self.R**2 - u**2, 0, None)), np.inf)


@dataclass(frozen=True)
class Sphere:
    R: float

    def s(self, X, Y):
        r2 = X**2 + Y**2
        return np.where(r2 < self.R**2, self.R - np.sqrt(np.clip(self.R**2 - r2, 0, None)), np.inf)


class Foundation:
    """A pad's face on a grid, ready to be pressed. ``n`` grid points along the length (width scaled to match)."""

    def __init__(self, g: PadGeometry, k_a: float = 1e9, n: int = 400, normals: bool = False):
        self.g, self.k_a, self.normals = g, k_a, normals
        L, W = g.length_mm * MM, g.width_mm * MM
        ny = max(2, int(round(n * W / L)))
        x = (np.arange(n) + 0.5) / n * L - L / 2; y = (np.arange(ny) + 0.5) / ny * W - W / 2
        self.X, self.Y = np.meshgrid(x, y, indexing="ij")
        self.dA = (L / n) * (W / ny)
        self.H = face_height(g, self.X / MM, self.Y / MM) * MM
        hx, hy = np.gradient(self.H, x, y)
        nz = 1 / np.sqrt(1 + hx**2 + hy**2)
        self.N = np.stack([-hx * nz, -hy * nz, nz], -1)
        self.area_factor = 1 / nz if normals else np.ones_like(nz)

    def pressure(self, ind, u, o=(0.0, 0.0)):
        d, ax, ay = u
        Xo, Yo = self.X - o[0], self.Y - o[1]
        delta = self.H + d - ind.s(Xo, Yo) - ax * Yo + ay * Xo
        return self.k_a * np.clip(delta, 0, None)

    def wrench(self, ind, u, o=(0.0, 0.0)):
        """(F, M about (o, 0), active area [m^2], centre of pressure (x, y) of the vertical load)."""
        p = self.pressure(ind, u, o)
        dA = self.dA * self.area_factor
        n = self.N if self.normals else np.array([0.0, 0.0, 1.0])
        t = p[..., None] * n * dA[..., None] if self.normals else (p * dA)[..., None] * n
        F = t.reshape(-1, 3).sum(0)
        r = np.stack([self.X - o[0], self.Y - o[1], self.H], -1).reshape(-1, 3)
        M = np.cross(r, t.reshape(-1, 3)).sum(0)
        fz = t[..., 2]
        cop = (np.array([(fz * self.X).sum(), (fz * self.Y).sum()]) / fz.sum()) if fz.sum() > 0 else np.array([np.nan, np.nan])
        return F, M, float((p > 0).sum() * self.dA), cop

    def G(self, ind, u, o=(0.0, 0.0)):
        F, M, _, _ = self.wrench(ind, u, o)
        return np.array([F[2], -M[0], -M[1]])

    def equilibrium(self, ind, F, alpha=(0.0, 0.0), o=(0.0, 0.0), d_max=None):
        """Approach d with F_z = F at fixed tilt alpha (root of a monotone function)."""
        d_max = d_max or self.g.thickness_mm * MM
        f = lambda d: self.wrench(ind, (d, *alpha), o)[0][2] - F
        lo = -self.g.thickness_mm * MM
        return brentq(f, lo, d_max, xtol=1e-12)

    def stiffness(self, ind, u, o=(0.0, 0.0), h=None):
        """K = dG/du by central differences (steps: 1e-3 of the approach, 1e-5 rad)."""
        h = h or (max(abs(u[0]), 1e-6) * 1e-3, 1e-5, 1e-5)
        K = np.zeros((3, 3))
        for j in range(3):
            e = np.zeros(3); e[j] = h[j]
            K[:, j] = (self.G(ind, np.add(u, e), o) - self.G(ind, np.subtract(u, e), o)) / (2 * h[j])
        return K
