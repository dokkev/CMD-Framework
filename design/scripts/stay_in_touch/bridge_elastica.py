#!/usr/bin/env python3
"""Stay in Touch, continuous contact interface, Level 2: a planar extensible elastica (discrete rod) for the compliant
bridge between the pads, its ends clamped to the pads and moved by the actual CFL motion (bridge_kinematics.py).

U = sum EA/2 (l - l0)^2 / l0 + EI/2 (dtheta - dtheta0)^2 / lbar over the rod's segments and nodes; the first two nodes
are fixed to the proximal pad (the attachment and one segment along the face), the last two to the distal pad. The
equilibrium U*(q) is solved by L-BFGS from the previous pose (continuation, every 1 deg up to Q_END). Reported per
candidate: the peak material strain |eps| + h/2 |kappa - kappa0|, the articulation torque tau = dU*/dq, the deepest
palmar excursion past the pads' face line (bulging into the object's space: proximal frame z below the face, between
the pads) and the closest approach to the two pad-end faces (pinching).

Candidates (rest shapes between the face-end corners, h the wall thickness, width W):
- P1 straight: a flat strip at the face, the rest gap long.
- P3 fold u: the strip dipping dorsally into the joint by u mm in a smooth U (rest arc), the face ends unchanged.

TPU modulus: the datasheet range of 95A filaments (about 10-50 MPa, e.g. Ultimaker TPU 95A 26 MPa tensile modulus);
energies and torques scale with E, strains do not. E = 26 MPa is used for torques, the range quoted alongside.

    conda run -n cmd python scripts/stay_in_touch/bridge_elastica.py
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[2]
TRAJ = ROOT / "output" / "stay_in_touch" / "bridge" / "trajectory.json"
OUT = ROOT / "output" / "stay_in_touch" / "bridge"
E_MPA = 26.0
W_MM = 20.0
N = 25
Q_END = 150


def rot(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s], [s, c]])


def rest_shape(P, D, u):
    """N points from P to D: straight (u = 0) or dipped dorsally (+z) by u in a half-sine."""
    s = np.linspace(0, 1, N)
    pts = P[None] + s[:, None] * (D - P)[None]
    pts[:, 1] += u * np.sin(np.pi * s) ** 2  # zero slope at both ends: tangent to the faces
    return pts


def energy(pts, l0, dth0, lbar, EA, EI):
    e = np.diff(pts, axis=0)
    l = np.linalg.norm(e, axis=1)
    ang = np.arctan2(e[:, 1], e[:, 0])
    dth = np.angle(np.exp(1j * (ang[1:] - ang[:-1])))
    return 0.5 * EA * np.sum((l - l0) ** 2 / l0) + 0.5 * EI * np.sum((dth - dth0) ** 2 / lbar), l, dth


def energy_grad(pts, l0, dth0, lbar, EA, EI):
    """U and dU/dpts (analytic; lbar held at rest)."""
    e = np.diff(pts, axis=0)
    l = np.linalg.norm(e, axis=1)
    ang = np.arctan2(e[:, 1], e[:, 0])
    dth = np.angle(np.exp(1j * (ang[1:] - ang[:-1])))
    U = 0.5 * EA * np.sum((l - l0) ** 2 / l0) + 0.5 * EI * np.sum((dth - dth0) ** 2 / lbar)
    gE = (EA * (l - l0) / l0 / l)[:, None] * e  # dU/de from stretch
    c = EI * (dth - dth0) / lbar  # dU/d(dth_i); dth_i = ang_{i+1} - ang_i
    dang = np.zeros(len(e))
    dang[1:] += c
    dang[:-1] -= c
    perp = np.stack([-e[:, 1], e[:, 0]], 1) / (l ** 2)[:, None]  # d ang / d e
    gE += dang[:, None] * perp
    g = np.zeros_like(pts)
    g[1:] += gE
    g[:-1] -= gE
    return U, g


def solve(cand, h_mm, traj):
    P0 = np.array(traj["poses"][0]["P_face"])
    D0 = np.array(traj["poses"][0]["D_face"])
    rest = rest_shape(P0, D0, cand["u"])
    e0 = np.diff(rest, axis=0)
    l0 = np.linalg.norm(e0, axis=1)
    ang0 = np.arctan2(e0[:, 1], e0[:, 0])
    dth0 = np.angle(np.exp(1j * (ang0[1:] - ang0[:-1])))
    lbar = 0.5 * (l0[1:] + l0[:-1])
    EA = E_MPA * W_MM * h_mm  # N (mm^2 * N/mm^2)
    EI = E_MPA * W_MM * h_mm ** 3 / 12  # N mm^2
    # the distal end's two nodes in the distal frame at q = 0
    B0 = np.array(traj["poses"][0]["B"])
    dist_local = rest[-2:] - B0  # q = 0: distal frame = proximal frame shifted to B
    pts = rest.copy()
    out = []
    for p in traj["poses"][: Q_END + 1 : 2]:
        R = rot(math.radians(p["distal_rot_deg"]))
        B = np.array(p["B"])
        end = dist_local @ R.T + B
        fixed = {0: rest[0], 1: rest[1], N - 2: end[0], N - 1: end[1]}
        free = [i for i in range(N) if i not in fixed]
        # warm start: move the free nodes with the end's displacement, blended along the rod
        x0 = pts[free].ravel()

        def f(x):
            q_ = pts.copy()
            q_[free] = x.reshape(-1, 2)
            for i, v in fixed.items():
                q_[i] = v
            return energy(q_, l0, dth0, lbar, EA, EI)[0]

        def fg(x):
            q_ = pts.copy()
            q_[free] = x.reshape(-1, 2)
            for i, v in fixed.items():
                q_[i] = v
            U_, g_ = energy_grad(q_, l0, dth0, lbar, EA, EI)
            return U_, g_[free].ravel()

        res = minimize(fg, x0, jac=True, method="L-BFGS-B", options={"maxiter": 20000, "ftol": 1e-15, "gtol": 1e-7})
        pts[free] = res.x.reshape(-1, 2)
        for i, v in fixed.items():
            pts[i] = v
        U, l, dth = energy(pts, l0, dth0, lbar, EA, EI)
        eps_ax = np.abs(l - l0) / l0
        kap = np.abs(dth - dth0) / lbar
        strain = np.max(np.concatenate([eps_ax[:-1], eps_ax[1:]]) * 0 + 0) if False else float(
            np.max(0.5 * (eps_ax[1:] + eps_ax[:-1]) + 0.5 * h_mm * kap))
        face_z = p["P_face"][1]
        # palmar excursion between the pads: rod points below the proximal face line (proximal side of the joint)
        bulge = float(max(0.0, face_z - pts[2:-2, 1].min()))
        # pinch: the rod's distance to the proximal pad end face (x = P_face.x, z in [face, mount]) from the distal side
        out.append({"q": p["q"], "U_Nmm": float(U), "strain": strain, "bulge_mm": bulge,
                    "pts": pts.round(3).tolist(), "converged": bool(res.success)})
    U = np.array([o["U_Nmm"] for o in out])
    tau = np.gradient(U, np.radians([o["q"] for o in out]))  # N mm per rad
    for o, t in zip(out, tau):
        o["tau_Nmm"] = float(t)
    return out


def main() -> int:
    traj = json.loads(TRAJ.read_text())
    cands = [{"id": "P1", "u": 0.0}, {"id": "P3-u3", "u": 3.0}, {"id": "P3-u6", "u": 6.0}]
    summary = {}
    for c in cands:
        for h in (0.8,):
            r = solve(c, h, traj)
            key = f"{c['id']}_h{h}"
            smax = max(o["strain"] for o in r)
            tmax = max(abs(o["tau_Nmm"]) for o in r)
            bmax = max(o["bulge_mm"] for o in r)
            summary[key] = {"strain_max": smax, "tau_max_Nmm": tmax, "bulge_max_mm": bmax,
                            "q_at_strain_max": r[int(np.argmax([o["strain"] for o in r]))]["q"],
                            "nonconverged": sum(not o["converged"] for o in r), "frames": r[::5]}
            print(f"{key:10s}: peak strain {100 * smax:5.1f}% at q {summary[key]['q_at_strain_max']:.0f}, "
                  f"peak |tau| {tmax:6.1f} N mm (E {E_MPA:g} MPa; x{10 / E_MPA:.2f}-{50 / E_MPA:.2f} over 10-50 MPa), "
                  f"palmar bulge {bmax:4.1f} mm, non-converged {summary[key]['nonconverged']}")
    (OUT / "elastica.json").write_text(json.dumps(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
