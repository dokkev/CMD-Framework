"""Build parameters (for CAD, e.g. Onshape) of a linkage finger: every point at q = 0 in the proximal frame (O at
the origin, +x distal, +z dorsal), bar lengths and bows, pad rectangles, pivots and servos.

    python scripts/research/hardware/build_params.py joint JOINT_YAML FRONT_CSV OUT_JSON   # a joint front's best-CoDe design, every hand
    python scripts/research/hardware/build_params.py run SEEDS_CSV ROLE OUT_JSON           # a portfolio's design (its run's run.json config)
"""
import csv, json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts/research/hardware")]
from core.optimization.mechanism import read_config_file
from core.optimization.linkage.mechanism import MECHANISM
from visualize.finger.view import view_of


def arc_mid(p, q, sag):
    """The middle of a bar p -> q bowed by ``sag`` (positive: to the left of p -> q)."""
    p, q = np.array(p), np.array(q); d = q - p; L = np.linalg.norm(d)
    return (p + q) / 2 + sag * np.array((-d[1], d[0])) / L


def hand_params(base, c, x):
    v = dict(zip(base.variable_names, x))
    rep = base.report(base.evaluate(x, c))
    A = (v["a_x_mm"], v["a_z_mm"]); Ap = (v["ap_x_mm"], v["ap_z_mm"])
    B = (rep["b_built_x_mm"], rep["b_built_z_mm"]); Bp = (B[0] + rep["bp_from_b_x_mm"], B[1] + rep["bp_from_b_z_mm"])
    C = (B[0] + v["bc_length_mm"], B[1])
    view = view_of("linkage", c, x)
    pk = c.packaging
    return dict(x=v, A=A, Ap=Ap, B=B, Bp=Bp, C=C, BpB=(rep["bp_from_b_x_mm"], rep["bp_from_b_z_mm"]),
                OC=math.dist((0, 0), C), OA=math.dist((0, 0), A), OAp=math.dist((0, 0), Ap), AAp=math.dist(A, Ap),
                BBp=math.dist(B, Bp), BC=v["bc_length_mm"], BpC=math.dist(Bp, C),
                ABp=rep["abp_mm"], ApB=rep["apb_mm"], sag_ABp=rep["bar_a_bp_sagitta_mm"], sag_ApB=rep["bar_ap_b_sagitta_mm"],
                mid_ABp=arc_mid(A, Bp, rep["bar_a_bp_sagitta_mm"]).tolist(), mid_ApB=arc_mid(Ap, B, rep["bar_ap_b_sagitta_mm"]).tolist(),
                prox_pad=np.round(np.asarray(view.proximal_pad()), 2).tolist(), dist_pad=np.round(np.asarray(view.distal_pad(0.0)), 2).tolist(),
                pad_h=(pk.proximal_pad.height_mm, pk.distal_pad.height_mm),
                pivots=(pk.a_pivot_diameter_mm, pk.ap_pivot_diameter_mm, pk.b_pivot_diameter_mm, pk.bp_pivot_diameter_mm),
                tilt=v["servo_tilt_deg"], servo=(pk.pip_servo.radius_mm, pk.pip_servo.rear_extent_mm, pk.pip_servo.depth_mm),
                bar_width=c.linkage_occlusion_width_mm,
                report={k: rep[k] for k in ("c_pad_mean", "ma_wc", "q_max_deg", "finger_length_mm", "gamma_min_deg", "gamma_max_deg",
                                            "pad_clearance_mm", "driver_link_servo_mm", "proximal_support_length_mm", "distal_support_length_mm")})


def joint_front(yaml, front):
    import joint
    s = read_config_file(ROOT / yaml)
    base, cfg = joint.joint_config(s, s["thickness_mm"])
    J = joint.Joint(base, cfg)
    r = min(csv.DictReader(open(front)), key=lambda r: float(r["code_score"]))
    out = {"yaml": yaml, "front": front, "seed": r["seed"], "code_score": float(r["code_score"])}
    for h in J.hands:
        out[h] = hand_params(base, cfg.of(h), [float(v) for v in r[f"x_{h}"].split(";")])
    return out


def portfolio(seeds, role):
    r = next(r for r in csv.DictReader(open(seeds)) if role in r["seed_role"].split(";"))
    run = Path(seeds).parent.parent / Path(r["run"]).name
    c = MECHANISM.config_from_json(json.load(open(run / "run.json"))["config"])
    return {"seeds": seeds, "role": role, "run": r["run"], "hand": hand_params(MECHANISM, c, MECHANISM.read_design(r))}


if __name__ == "__main__":
    mode, *args = sys.argv[1:]
    out = joint_front(*args[:2]) if mode == "joint" else portfolio(*args[:2])
    json.dump(out, open(args[2], "w"), indent=1, default=float)
    for k, d in out.items():
        if isinstance(d, dict):
            print(k, {n: d[n] for n in ("A", "Ap", "B", "Bp", "C", "ApB", "ABp", "sag_ABp", "sag_ApB", "prox_pad", "dist_pad")}, d["report"])
