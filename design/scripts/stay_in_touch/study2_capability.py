"""SiT Study 2C/2E: wrench capability of the contact sets the simulator actually generates (S2-31, native MuJoCo 4.1,
5 N, each pad's calibrated stiffness) against a continuous support of the same footprint.

For each (pad, multi-CCD, object): the force-bearing contacts' positions and normals; capacities at preload Fn = 5 N
(``core.contact_mechanics.capability``: friction pyramid m = 16, mu = 1.3) with and without MuJoCo's explicit torsional
friction (mu_t = 0.003 m, condim 4), wrench about the object's footprint centre on the pad top. Reference: a dense grid
over the object's footprint on a flat face (continuous support, same mu). Normalised: mu_eff = Ft / Fn, r_eff = M / Fn
[mm].

    uv run python scripts/stay_in_touch/study2_capability.py"""
import json
from pathlib import Path
import numpy as np
from core.contact_mechanics import capability as cap

MM = 1e-3
ROOT = Path(__file__).resolve().parents[3]
G = json.loads((ROOT / "report/SiT/data/study2_contact_geometry_mj41.json").read_text())
FOOT = {"sphere": None, "cylinder_across": (5, 8), "cube": (5, 5)}
FN, MU, MT = 5.0, 1.3, 0.003
out = {"_meta": {"Fn_N": FN, "mu": MU, "mu_t_m": MT, "pyramid_m": 16, "source": "report/SiT/data/study2_contact_geometry_mj41.json",
                 "script": "design/scripts/stay_in_touch/study2_capability.py"}}


def norm(c):
    return {k: (None if v is None else (v / FN if k.startswith("Ft") else v / FN / MM)) for k, v in c.items()}


for o, fp in FOOT.items():
    if fp is None:
        continue
    g = np.linspace(-1, 1, 21)
    P = np.array([[x * fp[0] * MM, y * fp[1] * MM, 0.0] for x in g for y in g])
    out[f"continuous|{o}"] = {"no_torsion": norm(cap.capacities(P, np.tile([0, 0, 1.0], (len(P), 1)), FN, MU, 16))}
for k, r in G.items():
    if k.startswith("_"):
        continue
    act = [c for c in r["contacts"] if c["active"]]
    P = np.array([c["pos_mm"] for c in act]) * MM; N = np.array([c["normal"] for c in act])
    if N[:, 2].mean() < 0:
        N = -N
    o = np.r_[P[:, :2].mean(0), P[:, 2].max()]
    out[k] = {"n_contacts": len(act), "no_torsion": norm(cap.capacities(P, N, FN, MU, 16, 0.0, o)),
              "with_torsion": norm(cap.capacities(P, N, FN, MU, 16, MT, o))}
(ROOT / "report/SiT/data/study2_analysis").mkdir(parents=True, exist_ok=True)
(ROOT / "report/SiT/data/study2_analysis/capability_generated_contacts.json").write_text(json.dumps(out, indent=1))
f = lambda v: "  –  " if v is None else f"{v:5.2f}"
print("key                       n | mu_x  mu_y | rMx  rMy  rMz (mm) | rMz with condim-4 torsion")
for k, v in out.items():
    if k.startswith("_"):
        continue
    a = v["no_torsion"]; t = v.get("with_torsion", {})
    print(f"{k:24s} {v.get('n_contacts', '-'):>2} | {f(a['Ft_x'])} {f(a['Ft_y'])} | {f(a['M_x'])} {f(a['M_y'])} {f(a['M_z'])} | {f(t.get('M_z'))}")


# ---- morphology-constrained continuous reference: the pad's own face, active region at Winkler equilibrium ---------
from core.contact_mechanics.foundation import Block, Cylinder, Foundation, Sphere  # noqa: E402
from core.contact_surface import pad  # noqa: E402

IND = {"sphere": Sphere(10 * MM), "cylinder_across": Cylinder(5 * MM, 8 * MM, "y"), "cube": Block(5 * MM, 5 * MM)}
print("\nmorphology's own continuous face (Winkler k_a 1e9, active region at 5 N, face normals, up to 400 points):")
for p in ("C", "F", "flat", "W", "bump"):
    fnd = Foundation(pad(p).geometry, k_a=1e9, n=400, normals=True)
    for o, ind in IND.items():
        d = fnd.equilibrium(ind, FN); pr = fnd.pressure(ind, (d, 0, 0)); act = pr > 0
        P = np.column_stack([fnd.X[act], fnd.Y[act], fnd.H[act]]); N = fnd.N[act]
        if len(P) > 400:
            idx = np.random.default_rng(0).choice(len(P), 400, replace=False); P, N = P[idx], N[idx]
        oo = np.r_[0.0, 0.0, P[:, 2].max()]
        c = norm(cap.capacities(P, N, FN, MU, 16, 0.0, oo))
        out[f"face|{p}|{o}"] = {"n_points": int(act.sum()), "active_area_mm2": float(act.sum() * fnd.dA / MM**2), "no_torsion": c}
        print(f"face|{p:4s}|{o:16s} area {act.sum() * fnd.dA / MM**2:6.2f} mm2 | {f(c['Ft_x'])} {f(c['Ft_y'])} | {f(c['M_x'])} {f(c['M_y'])} {f(c['M_z'])}")
(ROOT / "report/SiT/data/study2_analysis/capability_generated_contacts.json").write_text(json.dumps(out, indent=1))
