"""Contact wrench capability (SiT Study 0 §7b): which wrenches a contact set can support at a given normal preload.

Static linear programs (scipy ``linprog``), not dynamics. Contact i at p_i with unit normal n_i (into the object) and
friction coefficient mu: its force lies in the friction cone, approximated by an inscribed pyramid of ``m`` generators
g_ij = n_i + mu (cos phi_j t1_i + sin phi_j t2_i) (the cone's capacity in a generator direction is exact, between
generators it is mu cos(pi/m)); optional explicit torsional friction (MuJoCo condim 4) |tau_i| <= mu_t f_n,i about n_i.
Wrench on the object about o: w = sum_i [f_i ; (p_i - o) x f_i + tau_i n_i].

``max_wrench(contacts, direction, Fn, fixed)``: maximize direction . w subject to the total normal preload
sum_i f_i . z = Fn and any components fixed in ``fixed`` ({index: value}, index 0..5 = Fx, Fy, Fz, Mx, My, Mz).
Unbounded results (``inf``) mean wedging: on flanks steeper than the friction angle's complement a rigid contact set
self-locks; a compliant interface bounds it. Response (what a compliance law generates) is not capability (what unilateral contact and friction admit); this
module computes capability only.
"""

from __future__ import annotations

import numpy as np
from scipy.optimize import linprog


def _frame(n):
    n = n / np.linalg.norm(n)
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    t1 = np.cross(n, a); t1 /= np.linalg.norm(t1)
    return n, t1, np.cross(n, t1)


def wrench_basis(points, normals, mu, m=8, mu_t=0.0, o=(0.0, 0.0, 0.0)):
    """Columns: the wrench of each nonnegative variable (pyramid generators, then +-torsion per contact), and the
    row giving each variable's contribution to the normal preload (z)."""
    cols, pre = [], []
    o = np.asarray(o, float)
    for p, nrm in zip(np.atleast_2d(points), np.atleast_2d(normals)):
        n, t1, t2 = _frame(np.asarray(nrm, float)); r = np.asarray(p, float) - o
        for j in range(m):
            ph = 2 * np.pi * j / m
            g = n + mu * (np.cos(ph) * t1 + np.sin(ph) * t2)
            cols.append(np.r_[g, np.cross(r, g)]); pre.append(g[2])
        if mu_t > 0:  # torsion bounded by mu_t times this contact's normal force: tau = s, with |s| <= mu_t f_n
            for sgn in (1.0, -1.0):  # a generator pair carrying normal force with torsion of either sign
                for j in range(m):
                    ph = 2 * np.pi * j / m
                    g = n + mu * (np.cos(ph) * t1 + np.sin(ph) * t2)
                    cols.append(np.r_[g, np.cross(r, g) + sgn * mu_t * n]); pre.append(g[2])
    return np.array(cols).T, np.array(pre)


def max_wrench(points, normals, direction, Fn, mu=1.0, m=8, mu_t=0.0, fixed=None, o=(0.0, 0.0, 0.0)):
    """Largest direction . w over the admissible set at normal preload Fn; None if infeasible."""
    B, pre = wrench_basis(points, normals, mu, m, mu_t, o)
    A_eq = [pre]; b_eq = [Fn]
    for idx, val in (fixed or {}).items():
        A_eq.append(B[idx]); b_eq.append(val)
    res = linprog(-(np.asarray(direction, float) @ B), A_eq=np.array(A_eq), b_eq=np.array(b_eq), bounds=(0, None), method="highs")
    if res.status == 3:  # unbounded: wedging. Some cone directions carry no or negative preload (steep flanks with
        return float("inf")  # mu above the flank's cot), so internal forces grow without using the preload (rigid self-locking)
    return None if res.status != 0 else float(-res.fun)


def capacities(points, normals, Fn, mu=1.0, m=8, mu_t=0.0, o=(0.0, 0.0, 0.0)):
    """Representative pure capacities at preload Fn (other force and moment components held at zero where named):
    tangential force (x, y) with zero moments about o; bending moments (Mx, My) with zero tangential force; torsion Mz
    with zero tangential force and zero bending."""
    e = np.eye(6)
    zero = lambda *idx: {i: 0.0 for i in idx}
    return {
        "Ft_x": max_wrench(points, normals, e[0], Fn, mu, m, mu_t, zero(1, 3, 4, 5), o),
        "Ft_y": max_wrench(points, normals, e[1], Fn, mu, m, mu_t, zero(0, 3, 4, 5), o),
        "M_x": max_wrench(points, normals, e[3], Fn, mu, m, mu_t, zero(0, 1, 5), o),
        "M_y": max_wrench(points, normals, e[4], Fn, mu, m, mu_t, zero(0, 1, 5), o),
        "M_z": max_wrench(points, normals, e[5], Fn, mu, m, mu_t, zero(0, 1, 3, 4), o),
    }
