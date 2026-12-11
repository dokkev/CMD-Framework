"""Build parameters (for CAD, e.g. Onshape) of a joint design's hands: every point at q = 0 in the proximal
frame (O at the origin, +x distal, +z dorsal), bar lengths and bows, pad rectangles, pivots and servos.

    python scripts/research/hardware/build_params.py JOINT_YAML FRONT_CSV OUT_JSON   # the front's best-CoDe design
"""
import csv, json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[3]; sys.path[:0] = [str(ROOT), str(ROOT / "scripts/research/hardware")]
import joint
from core.optimization.mechanism import read_config_file
from visualize.finger.view import view_of
s = read_config_file(ROOT / sys.argv[1])
base, cfg = joint.joint_config(s, s["thickness_mm"])
J = joint.Joint(base, cfg)
rows = list(csv.DictReader(open(sys.argv[2])))
r = min(rows, key=lambda r: float(r['code_score']))
out = {"yaml": sys.argv[1], "front": sys.argv[2], "seed": r["seed"], "code_score": float(r["code_score"])}
def arc_mid(p, q, sag):
    p, q = np.array(p), np.array(q); d = q - p; L = np.linalg.norm(d)
    return (p + q) / 2 + sag * np.array((-d[1], d[0])) / L
for h in J.hands:
    x = [float(v) for v in r[f"x_{h}"].split(";")]
    c = cfg.of(h); v = dict(zip(base.variable_names, x))
    rep = base.report(base.evaluate(x, c))
    A = (v["a_x_mm"], v["a_z_mm"]); Ap = (v["ap_x_mm"], v["ap_z_mm"])
    B = (rep["b_built_x_mm"], rep["b_built_z_mm"]); Bp = (B[0] + rep["bp_from_b_x_mm"], B[1] + rep["bp_from_b_z_mm"])
    C = (B[0] + v["bc_length_mm"], B[1])
    view = view_of("linkage", c, x)
    pk = c.packaging
    d = dict(x=v, A=A, Ap=Ap, B=B, Bp=Bp, C=C, OC=math.dist((0, 0), C), OA=math.dist((0, 0), A), OAp=math.dist((0, 0), Ap), AAp=math.dist(A, Ap),
             BBp=math.dist(B, Bp), BC=v["bc_length_mm"], BpC=math.dist(Bp, C),
             ABp=rep["abp_mm"], ApB=rep["apb_mm"], sag_ABp=rep["bar_a_bp_sagitta_mm"], sag_ApB=rep["bar_ap_b_sagitta_mm"],
             mid_ABp=arc_mid(A, Bp, rep["bar_a_bp_sagitta_mm"]).tolist(), mid_ApB=arc_mid(Ap, B, rep["bar_ap_b_sagitta_mm"]).tolist(),
             prox_pad=np.round(np.asarray(view.proximal_pad()), 2).tolist(), dist_pad=np.round(np.asarray(view.distal_pad(0.0)), 2).tolist(),
             pad_h=(pk.proximal_pad.height_mm, pk.distal_pad.height_mm), pivots=(pk.a_pivot_diameter_mm, pk.ap_pivot_diameter_mm, pk.b_pivot_diameter_mm, pk.bp_pivot_diameter_mm),
             tilt=v["servo_tilt_deg"], servo=(pk.pip_servo.radius_mm, pk.pip_servo.rear_extent_mm, pk.pip_servo.depth_mm),
             report={k: rep[k] for k in ("c_pad_mean", "ma_wc", "q_max_deg", "finger_length_mm", "gamma_min_deg", "gamma_max_deg", "pad_clearance_mm", "driver_link_servo_mm", "proximal_support_length_mm", "distal_support_length_mm")})
    out[h] = d
json.dump(out, open(sys.argv[3], "w"), indent=1, default=float)
for h in J.hands:
    d = out[h]; print(h, {k: d[k] for k in d if k not in ("x", "report")}); print("  ", d["report"])
