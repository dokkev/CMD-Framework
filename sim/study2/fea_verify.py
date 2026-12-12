"""SiT Study 2 Experiment F0: verification of the static FEA (``fea_core``).

F0.1 material: gradient and Hessian of the Neo-Hookean energy against finite differences on a distorted mesh; uniaxial
stress (lateral stretch solved for zero lateral stress) gives the small-strain modulus E and Poisson ratio nu.
F0.2 contact: rigid sphere R = 10 mm on a thick bonded block (30 x 30 x 15 mm) against Hertz, small load (a << thickness),
two mesh resolutions, and the penalty stiffness x10.

    cd sim && uv run python study2/fea_verify.py out.json
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401
import fea_core as fc  # noqa: E402

MM = 1e-3


def material_checks(E=2.94e5, nu=0.45):
    m = fc.heightfield_mesh(lambda X, Y: 0.2 * np.sin(X) * np.cos(Y), 3, 3, 2, 1.0, 2, (1.5, 1.5), 1.0)
    x0 = m["pts"] * MM; mat = fc.NeoHookean(x0, m["tets"], E, nu)
    rng = np.random.default_rng(0); x = x0 + 0.05 * MM * rng.standard_normal(x0.shape)
    g, H = mat.grad_hess(x, x.size)
    d = rng.standard_normal(x.size) * 1e-9; e = 1e-9
    fd_g = (mat.energy(x + d.reshape(-1, 3)) - mat.energy(x - d.reshape(-1, 3))) / 2
    g2, _ = mat.grad_hess(x + d.reshape(-1, 3), x.size); g1, _ = mat.grad_hess(x - d.reshape(-1, 3), x.size)
    fd_H = (g2 - g1) / 2
    # uniaxial stress at a material point: F = diag(l, t, t), t from P_22 = 0
    from scipy.optimize import brentq
    def P(l, t):
        F = np.diag([l, t, t]); J = l * t * t; FiT = np.linalg.inv(F).T
        return mat.mu * (F - FiT) + mat.lam * np.log(J) * FiT
    rows = []
    for eps in (1e-4, -0.05, -0.2, 0.2):
        t = brentq(lambda t: P(1 + eps, t)[1, 1], 0.3, 2.0)
        rows.append({"axial_strain": eps, "P11_Pa": float(P(1 + eps, t)[0, 0]), "lateral_strain": t - 1, "secant_E_Pa": float(P(1 + eps, t)[0, 0] / eps)})
    return {"grad_rel_err": float(abs(fd_g - g @ d) / abs(g @ d)), "hess_rel_err": float(np.linalg.norm(fd_H - H @ d) / np.linalg.norm(H @ d)),
            "mu_Pa": mat.mu, "lambda_Pa": mat.lam, "K_Pa": E / (3 * (1 - 2 * nu)), "uniaxial": rows,
            "small_strain_E_Pa": rows[0]["secant_E_Pa"], "small_strain_nu": -rows[0]["lateral_strain"] / 1e-4}


def hertz(F, R, E, nu):
    Es = E / (1 - nu ** 2); d = (9 * F ** 2 / (16 * Es ** 2 * R)) ** (1 / 3); return d, np.sqrt(R * d)


def hertz_checks(E=2.94e5, nu=0.45, F=0.2):
    out = []
    d_h, a_h = hertz(F, 10 * MM, E, nu)
    for h, kap in ((0.5, 100), (0.3, 100), (0.3, 1000)):
        t0 = time.time()
        pr = fc.Press(lambda X, Y: np.zeros_like(X), (30.0, 30.0, 15.0), E, nu, h, 12, kap, (3.5, 3.5))
        pr.m["shape"]
        obj = fc.Rigid("sphere", (10 * MM,)); top = 0.0
        pr.zc = top + obj.low()
        for s in range(1, 5):
            r = pr.solve(obj, F * s / 4)
        a_eff = np.sqrt(pr.Atop[r["active"]].sum() / np.pi)
        out.append({"h_mm": h, "kappa_E_per_mm": kap, "n_nodes": pr.n, "indentation_mm": float((obj.low() - r["zc"]) / MM), "hertz_indentation_mm": d_h / MM,
                    "contact_radius_mm": float(a_eff / MM), "hertz_contact_radius_mm": a_h / MM, "residual_N": r["residual_N"],
                    "load_residual_N": r["load_residual_N"], "max_pen_um": float(r["gap"].max() / 1e-6), "wall_s": time.time() - t0})
        print(out[-1], flush=True)
    return out


if __name__ == "__main__":
    res = {"material": material_checks(), "material_nu049": material_checks(nu=0.49)}
    print(json.dumps(res["material"], indent=1), flush=True)
    res["hertz"] = hertz_checks()
    Path(sys.argv[1]).write_text(json.dumps(res, indent=1))
