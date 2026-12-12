"""SiT Study 2, Experiment F: quasi-static nonlinear FEA reference of a pad coupon pressed by a rigid object.

Why our own solver: no general FEA package is installed in the sim env (no FEniCS / scikit-fem / gmsh), and Drake's FEM is
dynamic (SAP, damped time stepping): one coarse block press took > 9 min without reaching a verified static state. This
is a static solver: the equilibrium is found by Newton's method on the total potential, so the residual is checked
directly (F0 verification in ``fea_verify.py``).

Physical solid: every SSoT pad is a heightfield solid, flat mounting face at z = -t and top face z = face_height(x, y)
(``core.contact_surface.face_height``: C's half ellipse, F's crown, flat, the continuous W wave, S6's spherical caps on
their base). It is meshed as a structured grid in x, y (spacing ``h`` under and around the object, coarser outside),
``nz`` layers in z graded toward the top face, each hexahedron split into six linear tetrahedra (Kuhn split, conforming
between neighbours). No collision decomposition is used: W and S6 are one connected solid each.

Material: compressible Neo-Hookean (Bonet & Wood): W = mu/2 (I1 - 3) - mu ln J + lambda/2 (ln J)^2, mu = E / 2(1 + nu),
lambda = E nu / (1 + nu)(1 - 2 nu); its small-strain limit is linear elasticity with (E, nu). Linear tetrahedra lock
volumetrically as nu -> 0.5, so nu = 0.45 is nominal and nu = 0.49 is a sensitivity checked against mesh refinement.
Nominal E0 = 0.294 MPa (the LUMO-like silicone assumed in ``sim/drake/two_pad_fem.py``: an assumed engineering value, not
measured). Boundary: mounting face bonded (all its nodes fixed).

Contact: rigid object given by its signed distance (box, sphere, cylinder) at a fixed orientation; frictionless penalty
on the pad's top-face nodes, traction = kappa * penetration with tributary areas (kappa = ``kappa_E_per_mm`` * E / mm;
the solution's sensitivity to kappa is part of F0). Loading: the object translates in z only (x, y and its orientation
held, as the MuJoCo/Drake ``z_only`` fixture) under a constant downward force F; its height is an unknown of the same
Newton system (total potential  Pi = W_el + W_pen - F * delta). Load ramped in ``n_load`` steps.

Output (object frame of S2-36): the force and moment on the object about o = (0, 0, 0), the vertical-force-weighted CoP,
the line of action at z = 0, indentation = low_z - z_centre (as ``tilt_measurands``), contact area, nodal tractions.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

MM = 1e-3


# ---------------------------------------------------------------- mesh
def grid_axis(half, fine_half, h_fine, h_coarse):
    inner = np.arange(-fine_half, fine_half + 1e-9, h_fine)
    left = -np.arange(fine_half + h_coarse, half + h_coarse - 1e-9, h_coarse)[::-1]
    right = np.arange(fine_half + h_coarse, half + h_coarse - 1e-9, h_coarse)
    pts = np.concatenate([left, inner, right])
    pts = np.clip(pts, -half, half)
    return np.unique(np.round(pts, 9))


def heightfield_mesh(top_fn, length_mm, width_mm, thick_mm, h_mm, nz, fine_half_mm, h_coarse_mm=2.0, grade=1.6, min_thick_mm=0.2):
    """Nodes [mm] and tets of the solid between z = -thick and z = top_fn(x, y)."""
    xs = grid_axis(length_mm / 2, min(fine_half_mm[0], length_mm / 2), h_mm, h_coarse_mm)
    ys = grid_axis(width_mm / 2, min(fine_half_mm[1], width_mm / 2), h_mm, h_coarse_mm)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    top = np.maximum(np.asarray(top_fn(X, Y), float), -thick_mm + min_thick_mm)  # a face reaching the mounting plane keeps a thin rim
    s = 1.0 - (1.0 - np.linspace(0, 1, nz + 1)) ** grade  # finer toward the top face
    Z = -thick_mm + (top + thick_mm)[..., None] * s
    nx, ny = len(xs), len(ys)
    pts = np.stack([np.broadcast_to(X[..., None], Z.shape), np.broadcast_to(Y[..., None], Z.shape), Z], -1).reshape(-1, 3)
    idx = np.arange(nx * ny * (nz + 1)).reshape(nx, ny, nz + 1)
    i, j, k = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1), np.arange(nz), indexing="ij")
    i, j, k = i.ravel(), j.ravel(), k.ravel()
    v = [idx[i, j, k], idx[i + 1, j, k], idx[i + 1, j + 1, k], idx[i, j + 1, k],
         idx[i, j, k + 1], idx[i + 1, j, k + 1], idx[i + 1, j + 1, k + 1], idx[i, j + 1, k + 1]]
    tets = np.concatenate([np.stack([v[0], v[a], v[b], v[6]], 1) for a, b in ((1, 2), (3, 2), (1, 5), (4, 5), (3, 7), (4, 7))])
    p = pts[tets]
    vol = np.einsum("ij,ij->i", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0])
    tets[vol < 0] = tets[vol < 0][:, [0, 2, 1, 3]]
    top_nodes = idx[:, :, nz].ravel(); bottom_nodes = idx[:, :, 0].ravel()
    # tributary area of the top-face nodes (true surface area of the top quads, a quarter to each corner)
    T = pts[idx[:, :, nz]]
    a1 = 0.5 * np.linalg.norm(np.cross(T[1:, :-1] - T[:-1, :-1], T[:-1, 1:] - T[:-1, :-1]), axis=-1)
    a2 = 0.5 * np.linalg.norm(np.cross(T[1:, :-1] - T[1:, 1:], T[:-1, 1:] - T[1:, 1:]), axis=-1)
    q = (a1 + a2) / 4
    A = np.zeros((nx, ny)); A[:-1, :-1] += q; A[1:, :-1] += q; A[:-1, 1:] += q; A[1:, 1:] += q
    return {"pts": pts, "tets": tets, "top": top_nodes, "top_area": A.ravel(), "bottom": bottom_nodes, "shape": (nx, ny, nz + 1),
            "vol_mm3": float(np.abs(vol).sum() / 6)}


# ---------------------------------------------------------------- material
class NeoHookean:
    def __init__(self, pts_m, tets, E, nu):
        self.tets = tets; self.mu = E / (2 * (1 + nu)); self.lam = E * nu / ((1 + nu) * (1 - 2 * nu))
        X = pts_m[tets]
        Dm = np.stack([X[:, 1] - X[:, 0], X[:, 2] - X[:, 0], X[:, 3] - X[:, 0]], -1)
        self.V0 = np.abs(np.linalg.det(Dm)) / 6
        B = np.linalg.inv(Dm)  # F = Ds B
        G = np.zeros((len(tets), 4, 3)); G[:, 1:] = B; G[:, 0] = -B.sum(1)
        self.G = G
        n = len(tets); dof = (3 * tets[:, :, None] + np.arange(3)).reshape(n, 12)
        self.rows = np.repeat(dof, 12, 1).ravel(); self.cols = np.tile(dof, (1, 12)).ravel(); self.dof = dof

    def F(self, x):
        return np.einsum("eai,eaj->eij", x[self.tets], self.G)

    def energy(self, x):
        F = self.F(x); J = np.linalg.det(F)
        if np.any(J <= 0):
            return np.inf
        lnJ = np.log(J)
        return float(np.sum(self.V0 * (0.5 * self.mu * (np.einsum("eij,eij->e", F, F) - 3) - self.mu * lnJ + 0.5 * self.lam * lnJ ** 2)))

    def grad_hess(self, x, n_dof):
        F = self.F(x); J = np.linalg.det(F); Fi = np.linalg.inv(F); lnJ = np.log(J); FiT = np.transpose(Fi, (0, 2, 1))
        P = self.mu * (F - FiT) + (self.lam * lnJ)[:, None, None] * FiT
        f = self.V0[:, None, None] * np.einsum("eij,eaj->eai", P, self.G)  # dW/dx_a
        g = np.bincount(self.dof.ravel(), f.reshape(-1), n_dof)
        I = np.eye(3)
        A = (self.mu * np.einsum("ik,jl->ijkl", I, I)[None]
             + (self.mu - self.lam * lnJ)[:, None, None, None, None] * np.einsum("eli,ejk->eijkl", Fi, Fi)
             + self.lam * np.einsum("eji,elk->eijkl", Fi, Fi))
        K = self.V0[:, None, None, None, None] * np.einsum("eijkl,eaj,ebl->eaibk", A, self.G, self.G, optimize=True)
        H = sp.coo_matrix((K.reshape(len(F), 144).ravel(), (self.rows, self.cols)), shape=(n_dof, n_dof)).tocsr()
        return g, H


# ---------------------------------------------------------------- rigid objects (signed distance in the object frame)
@dataclass
class Rigid:
    kind: str  # box | sphere | cylinder (axis along the object's y)
    half: tuple  # box half extents / (R,) / (R, half_length) [m]
    R: np.ndarray = field(default_factory=lambda: np.eye(3))  # orientation (object -> world)
    xy: tuple = (0.0, 0.0)

    def low(self):
        """Depth of the object's lowest point below its centre."""
        if self.kind == "sphere":
            return self.half[0]
        if self.kind == "box":
            c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * np.array(self.half)
            return -(c @ self.R.T)[:, 2].min()
        R_, hl = self.half; a = self.R[:, 1]  # cylinder lying: lowest point of the side or the rim
        return R_ * np.sqrt(max(0.0, 1 - a[2] ** 2)) + hl * abs(a[2])

    def sdf(self, x, zc):
        c = np.array([self.xy[0], self.xy[1], zc]); q = (x - c) @ self.R  # object frame
        if self.kind == "sphere":
            r = np.linalg.norm(q, axis=1); return r - self.half[0], (q / np.maximum(r, 1e-15)[:, None]) @ self.R.T
        if self.kind == "box":
            h = np.array(self.half); d = np.abs(q) - h
            out = np.linalg.norm(np.maximum(d, 0), axis=1); ins = np.minimum(d.max(1), 0)
            n = np.zeros_like(q)
            o = out > 0
            n[o] = np.maximum(d[o], 0) * np.sign(q[o]) / out[o, None]
            k = d[~o].argmax(1); n[~o, k] = np.sign(q[~o, k])
            return out + ins, n @ self.R.T
        R_, hl = self.half  # cylinder along y
        rr = np.hypot(q[:, 0], q[:, 2]); dr = rr - R_; dy = np.abs(q[:, 1]) - hl
        rad = np.stack([q[:, 0], np.zeros(len(q)), q[:, 2]], 1) / np.maximum(rr, 1e-15)[:, None]
        ax = np.zeros_like(q); ax[:, 1] = np.sign(q[:, 1])
        out = np.hypot(np.maximum(dr, 0), np.maximum(dy, 0)); ins = np.minimum(np.maximum(dr, dy), 0)
        n = np.where((dr > dy)[:, None], rad, ax)
        both = (dr > 0) & (dy > 0)
        n[both] = (np.maximum(dr, 0)[both, None] * rad[both] + np.maximum(dy, 0)[both, None] * ax[both]) / out[both, None]
        return out + ins, n @ self.R.T


# ---------------------------------------------------------------- static press
@dataclass
class Case:
    pad: str
    obj: str = "block16"  # block16 | cube10 | sphere10 | bar10
    F: float = 5.0
    tilt_axis: str = "x"
    tilt_deg: float = 0.0
    E: float = 2.94e5
    nu: float = 0.45
    h_mm: float = 0.5
    nz: int = 6
    kappa_E_per_mm: float = 100.0
    xy_mm: tuple = (0.0, 0.0)
    n_load: int = 4
    fine_half_mm: tuple | None = None


OBJ = {"block16": ("box", (8 * MM, 8 * MM, 4 * MM)), "cube10": ("box", (5 * MM,) * 3), "sphere10": ("sphere", (10 * MM,)),
       "bar10": ("box", (5 * MM, 35 * MM, 5 * MM)), "cylinder_across": ("cylinder", (5 * MM, 8 * MM))}


def rot(axis, deg):
    from scipy.spatial.transform import Rotation
    return Rotation.from_euler(axis, deg, degrees=True).as_matrix()


class Press:
    """Pad mesh + material, reused across object poses (tilt sweep, warm-started)."""

    def __init__(self, top_fn, dims_mm, E, nu, h_mm, nz, kappa_E_per_mm, fine_half_mm):
        t0 = time.time()
        self.m = heightfield_mesh(top_fn, *dims_mm, h_mm, nz, fine_half_mm)
        self.x0 = self.m["pts"] * MM; self.n = len(self.x0); self.ndof = 3 * self.n + 1
        self.mat = NeoHookean(self.x0, self.m["tets"], E, nu)
        free = np.ones(self.n, bool); free[self.m["bottom"]] = False
        self.free = np.concatenate([np.repeat(free, 3), [True]])
        self.top = self.m["top"]; self.Atop = self.m["top_area"] * MM ** 2; self.kappa = kappa_E_per_mm * E / MM
        self.x = self.x0.copy(); self.zc = None; self.build_s = time.time() - t0; self.lu = None; self.n_factor = 0

    def _pen(self, x, zc, obj):
        phi, n = obj.sdf(x[self.top], zc); g = np.maximum(0.0, -phi); return g, n

    def potential(self, x, zc, obj, F):
        e = self.mat.energy(x)
        g, _ = self._pen(x, zc, obj)
        return e + 0.5 * self.kappa * np.sum(self.Atop * g ** 2) + F * zc  # F * zc: the load's potential (downward force)

    def solve(self, obj, F, zc0=None, tol=1e-7, max_it=60, k_reg=1.0):
        x = self.x.copy(); zc = self.zc if zc0 is None else zc0
        it = 0; res = np.inf
        for it in range(max_it):
            gE, H = self.mat.grad_hess(x, 3 * self.n)
            g, n = self._pen(x, zc, obj)
            w = self.kappa * self.Atop * g  # traction force magnitude on each top node (pushes the node along n)
            grad = np.zeros(self.ndof); grad[:3 * self.n] = gE
            np.add.at(grad, (3 * self.top[:, None] + np.arange(3)).ravel(), (-w[:, None] * n).ravel())
            grad[-1] = F + np.sum(w * n[:, 2]) + k_reg * 0  # d/dzc of penalty: the object moving up reduces penetration
            # Gauss-Newton penalty Hessian: kappa A (J^T J) on active nodes, J = [-n (node), +n_z (zc)]
            act = g > 0
            ia = self.top[act]; ka = self.kappa * self.Atop[act]; na = n[act]
            di = (3 * ia[:, None] + np.arange(3))
            r = np.concatenate([np.repeat(di, 3, 1).ravel(), di.ravel(), np.full(di.size, self.ndof - 1), [self.ndof - 1]])
            c = np.concatenate([np.tile(di, (1, 3)).ravel(), np.full(di.size, self.ndof - 1), di.ravel(), [self.ndof - 1]])
            v = np.concatenate([(ka[:, None, None] * na[:, :, None] * na[:, None, :]).ravel(), (-ka[:, None] * na * na[:, 2:3]).ravel(),
                                (-ka[:, None] * na * na[:, 2:3]).ravel(), [np.sum(ka * na[:, 2] ** 2) + k_reg]])
            Hc = sp.coo_matrix((v, (r, c)), shape=(self.ndof, self.ndof)).tocsr()
            Hf = sp.bmat([[H, None], [None, sp.csr_matrix((1, 1))]]).tocsr() + Hc
            fr = self.free
            gf = grad[fr]; res = np.linalg.norm(gf[:-1], np.inf)
            scale = F
            if res < tol * scale and abs(gf[-1]) < 1e-4 * scale and it > 0:
                break
            A = Hf[fr][:, fr].tocsc()
            d, info = (None, 1) if self.lu is None else spla.cg(A, -gf, rtol=1e-8, maxiter=80, M=spla.LinearOperator(A.shape, self.lu.solve))
            if info != 0:  # (re)factor at the current state: the factor preconditions the following solves
                self.lu = spla.splu(A); self.n_factor += 1; d = self.lu.solve(-gf)
            dx = np.zeros(self.ndof); dx[fr] = d
            P0 = self.potential(x, zc, obj, F)
            a = min(1.0, 0.1 * MM / max(abs(dx[-1]), 1e-15), 0.3 * MM / max(np.abs(dx[:-1]).max(), 1e-15))  # step limit: no jump through the pad
            for _ in range(30):
                xn = x + a * dx[:-1].reshape(-1, 3); zn = zc + a * dx[-1]
                if self.potential(xn, zn, obj, F) <= P0 + 1e-4 * a * gf @ d:
                    break
                a *= 0.5
            x, zc = xn, zn
        self.x, self.zc = x, zc
        g, n = self._pen(x, zc, obj); w = self.kappa * self.Atop * g
        f_obj = -(w[:, None] * n)  # force on the object (reaction of the push on the pad nodes)
        return {"x": x, "zc": zc, "it": it, "residual_N": float(res), "load_residual_N": float(abs(np.sum(f_obj[:, 2]) - F)),
                "pts": x[self.top], "f_obj": f_obj, "gap": g, "active": g > 0}


def press_case(c: Case, tilts=None, press=None):
    """Solve a case (or a tilt sweep of it); returns S2-36 measurands per tilt."""
    from core.contact_mechanics import wrench as wr
    from core.contact_surface import face_height, pad
    g = pad(c.pad).geometry if c.pad != "halfspace" else None
    t0 = time.time()
    if press is None:
        if g is None:
            dims, top_fn = (60.0, 60.0, 30.0), (lambda X, Y: np.zeros_like(X))
        else:
            dims, top_fn = (g.length_mm, g.width_mm, g.thickness_mm), (lambda X, Y: face_height(g, X, Y))
        fh = c.fine_half_mm or ((11.0, 9.5) if c.obj in ("block16", "cube10") else (12.0, 9.5))
        press = Press(top_fn, dims, c.E, c.nu, c.h_mm, c.nz, c.kappa_E_per_mm, fh)
    kind, half = OBJ[c.obj]
    out = []
    for th in (tilts if tilts is not None else [c.tilt_deg]):
        obj = Rigid(kind, half, rot(c.tilt_axis, th), (c.xy_mm[0] * MM, c.xy_mm[1] * MM))
        low = obj.low(); top = float(press.x0[press.top][:, 2].max())
        if press.zc is None:
            press.zc = top + low  # touching
            for s in range(1, c.n_load + 1):
                r = press.solve(obj, c.F * s / c.n_load)
        else:
            r = press.solve(obj, c.F)
        f = r["f_obj"]; P = r["pts"]; a = r["active"]
        if not a.any():
            out.append({"tilt_deg": th, "valid": False}); continue
        o_ = np.array([c.xy_mm[0] * MM, c.xy_mm[1] * MM, 0.0])  # o under the object's centre; CoP relative to it (as tilt_measurands)
        Fw, Mo = wr.total_wrench(P[a], f[a], None, o_)
        cv = wr.cop_vertical(P[a], f[a]) - o_[:2]; la = wr.line_of_action(Fw, Mo, o_, 0.0) - o_[:2]
        Fz = f[a, 2]
        out.append({"tilt_deg": th, "valid": True, "F_N": Fw.tolist(), "M_o_Nmm": (Mo / MM).tolist(), "cop_vertical_mm": (cv / MM).tolist(),
                    "line_of_action_mm": (la / MM).tolist(), "indentation_mm": float((low - r["zc"]) / MM), "contact_area_mm2": float(press.Atop[a].sum() / MM ** 2),
                    "active_nodes": int(a.sum()), "p_max_kPa": float((Fz / press.Atop[a]).max() / 1e3), "newton_it": r["it"],
                    "residual_N": r["residual_N"], "load_residual_N": r["load_residual_N"], "max_pen_um": float(r["gap"].max() / 1e-6),
                    "J_min": float(np.linalg.det(press.mat.F(r["x"])).min()),
                    "strain_max": float(np.abs(np.linalg.eigvalsh(np.einsum("eki,ekj->eij", press.mat.F(r["x"]), press.mat.F(r["x"]))) - 1).max() / 2)})
    meta = {"pad": c.pad, "obj": c.obj, "F_N": c.F, "tilt_axis": c.tilt_axis, "E_Pa": c.E, "nu": c.nu, "h_mm": c.h_mm, "nz": c.nz,
            "kappa_E_per_mm": c.kappa_E_per_mm, "xy_mm": list(c.xy_mm), "n_nodes": press.n, "n_tets": int(len(press.m["tets"])),
            "solid_volume_mm3": press.m["vol_mm3"], "wall_s": time.time() - t0}
    return meta, out, press
