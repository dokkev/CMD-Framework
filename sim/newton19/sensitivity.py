"""Stay in Touch Track E: do the Track A and C conclusions depend on the time step or the solver's iteration count?

The core conditions are rerun unchanged except for the substep (x0.5, x1, x2 of each scene's own) or the solver's
iteration limit (10, 20 = the scenes' own, 50; line-search iterations scaled alike). The contact model (stiffness,
damping, friction) is untouched, so a change here is numerical, not physical.

Conditions:
- C2, point: sphere 20 N on one box (depth), sphere 5 N beside the seam of two boxes (drift or loss), cylinder 20 N
  on the seam of two boxes (loss), sphere traverse over two boxes (depth range).
- C2, hydroelastic: sphere 20 N on one box and on eight boxes (the split invariance).
- A6, point: the tilted cylinder (24 deg, 20 N) at the pad centre on the 4 mm and the 6 mm flat pad (pad and
  backing overlap).
Run with Newton 1.9 (sensitivity.py out.json)."""
import json, os, sys
import newton
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
_Solver = newton.solvers.SolverMuJoCo
ITER = {"scale": 1.0}


class Solver(_Solver):
    def __init__(self, *a, **k):
        k["iterations"] = max(1, round(k.get("iterations", 20) * ITER["scale"]))
        k["ls_iterations"] = max(1, round(k.get("ls_iterations", 50) * ITER["scale"]))
        super().__init__(*a, **k)


newton.solvers.SolverMuJoCo = Solver
import decomposition as dc, rim  # noqa: E402

MM = 1e-3


def conditions(dtf):
    dt = 1 / 240 * dtf
    yield "C2_point_sphere_n1_F20", lambda: dc.run(1, "sphere", "point", 20.0, -2.5 * MM, dt=dt)
    yield "C2_point_sphere_n2_F5_seam_side", lambda: dc.run(2, "sphere", "point", 5.0, -2.5 * MM, dt=dt)
    yield "C2_point_cylinder_n2_F20_seam", lambda: dc.run(2, "cylinder", "point", 20.0, 0.0, dt=dt)
    yield "C2_point_sphere_n2_traverse", lambda: dc.run(2, "sphere", "point", 5.0, -12 * MM, traverse=True, dt=dt)
    yield "C2_hydro_sphere_n1_F20", lambda: dc.run(1, "sphere", "hydro", 20.0, -2.5 * MM, dt=dt)
    yield "C2_hydro_sphere_n8_F20", lambda: dc.run(8, "sphere", "hydro", 20.0, -2.5 * MM, dt=dt)
    yield "A6_point_box4_tilt24_F20", lambda: rim.run(None, 24.0, 9.5, 20.0, "point", dt=dt)
    yield "A6_point_box6_tilt24_F20", lambda: rim.run(("box", 6.0), 24.0, 9.5, 20.0, "point", dt=dt)


def brief(r):
    if r.get("lost"): return "LOST"
    keys = ("depth_mm", "drift_mm", "contacts", "depth_range_mm", "pad_overlap_mm", "backing_overlap_mm", "ratio")
    return " ".join(f"{k} {r[k]:.3f}" for k in keys if k in r and isinstance(r[k], (int, float)))


if __name__ == "__main__":
    out = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
    for label, dtf, its in (("dt0.5", 0.5, 1.0), ("base", 1.0, 1.0), ("dt2", 2.0, 1.0), ("iter0.5", 1.0, 0.5), ("iter2.5", 1.0, 2.5)):
        ITER["scale"] = its
        for name, fn in conditions(dtf):
            k = f"{name}|{label}"
            if k in out: continue
            r = fn(); r = {a: b for a, b in r.items() if not isinstance(b, list)}; out[k] = r
            print(k, brief(r), flush=True)
            json.dump(out, open(sys.argv[1], "w"), indent=1)
