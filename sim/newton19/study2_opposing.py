"""SiT Study 2, P0: opposing contacts — an object squeezed between two pads of the same morphology.

Robot-facing question: does a pinched object stay between two pads, without being squeezed through a pad, ejected or
chattering, when the pads press straight (squeeze) or close by rotating about a joint (articulation)?

Scene: the bottom pad (with its backing) is static; the top pad, the same morphology turned face-down, sits on a
second body above the object. Object: sphere R10, 10 mm cube, or the walk task's cylinder R15 x 70 (axis across the
width), free to move and rotate.
- squeeze: the top body translates only (orientation held by inertia, lateral guide 300 N/m), pressed down by
  F = 5 or 20 N, ramped over 60 steps, held 240 steps.
- hinge:   the top body rotates about a joint axis along the pad's width, 25 mm behind the pad's rear end at its face
  height, driven by a torque that gives F at the pad's middle; the closing pad's contact moves along its face.
The top pad's own weight (0.1 kg) adds about 1 N. Logged per physics substep: object position and velocity, active contacts (both pads), backing contacts (both
backings), forces. Point contact per SIT_* environment variables; hydroelastic at 4 substeps.

    SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1 python study2_opposing.py out.json [pads]"""
import json, os, sys
import numpy as np, warp as wp, newton
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv
from study2_contacts import contact_state

MM = 1e-3
PADS = {"C": "half-ellipse (ellipse 4)", "F": "rounded flat (ellipse 6)", "W": "sine-wave (V1W)", "flat": "flat (box)", "bump": "bump", "bump_s6": "bump_s6"}
HINGE_X = -cv.HALF[0] - 25 * MM


def build(pad, obj, mode, kind):
    from newton.geometry import HydroelasticSDF
    prof = cv.PROFILES[PADS[pad]]; hydro = mode == "hydro"; train = cv.CONTACT_MODEL == "train" and not hydro
    ke = cv.TRAIN_KE if train else cv.KE0
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    if train: newton.solvers.SolverMuJoCo.register_custom_attributes(b)
    cfg = cv.make_cfg(mode, ke)
    R = 10 * MM if obj == "sphere" else 15 * MM if obj == "cylinder15" else 5 * MM
    zc = R + 0.0003
    body = b.add_body(xform=wp.transform((0.0, 0.0, zc), wp.quat_identity()))  # body 0: the object
    if obj == "sphere": b.add_shape_sphere(body, radius=R, cfg=cfg("obj")); I = (0.4 * 0.03 * R * R,) * 3
    elif obj == "cylinder15":
        b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=35 * MM, cfg=cfg("obj"))
        I = (0.03 * (3 * R * R + (70 * MM) ** 2) / 12, 0.03 * R * R / 2, 0.03 * (3 * R * R + (70 * MM) ** 2) / 12)
    else: b.add_shape_box(body, hx=R, hy=R, hz=R, cfg=cfg("obj")); I = (0.03 * (2 * R) ** 2 / 6,) * 3
    b.body_mass[body] = 0.03; b.body_inv_mass[body] = 1 / 0.03
    b.body_inertia[body] = wp.mat33(I[0], 0, 0, 0, I[1], 0, 0, 0, I[2]); b.body_inv_inertia[body] = wp.mat33(1 / I[0], 0, 0, 0, 1 / I[1], 0, 0, 0, 1 / I[2])
    back_bottom = cv.add_pad(b, prof, cfg, hydro, -1, narrow_backing=True)
    flip = wp.quat_from_axis_angle(wp.vec3(1, 0, 0), float(np.pi))  # face-down
    z_top = 2 * R + 0.0006
    if kind == "squeeze":
        top = b.add_body(xform=wp.transform((0.0, 0.0, z_top), flip))
        Itop = 10.0
    else:  # a link (no free joint of its own): the revolute below is its only joint
        top = b.add_link(xform=wp.transform((0.0, 0.0, z_top), flip))
        Itop = 1e-4
    b.body_mass[top] = 0.1; b.body_inv_mass[top] = 10.0
    b.body_inertia[top] = wp.mat33(Itop, 0, 0, 0, Itop, 0, 0, 0, Itop); b.body_inv_inertia[top] = wp.mat33(1 / Itop, 0, 0, 0, 1 / Itop, 0, 0, 0, 1 / Itop)
    back_top = cv.add_pad(b, prof, cfg, hydro, top, narrow_backing=True)
    if kind == "hinge":  # revolute about the world y axis through (HINGE_X, 0, z_top)
        j = b.add_joint_revolute(-1, top, axis=(0.0, 1.0, 0.0),
                             parent_xform=wp.transform((HINGE_X, 0.0, z_top), wp.quat_identity()),
                             child_xform=wp.transform((HINGE_X, 0.0, 0.0), wp.quat_inverse(flip)))  # x unchanged by the flip about x
        b.add_articulation([j])
    if train: cv.apply_train_attrs(b)
    model = b.finalize(); model.sit_obj_shape = 0; model.sit_backing_shape = back_bottom; model.sit_backing_shapes = [back_bottom, back_top]
    opts = cv.solver_opts(mode)
    pipe = cv.MujocoContacts() if opts["use_mujoco_contacts"] else newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, **opts)
    return model, pipe, solver, R, top


def run(pad, obj, mode, kind, F):
    model, pipe, solver, R, top = build(pad, obj, mode, kind)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    sub = 4 if mode == "hydro" else cv.SUBSTEPS; h = 1 / 240 / sub; log = []
    lever = -HINGE_X  # from the hinge to the pad's middle
    for i in range(300):
        Fi = F * min(1.0, (i + 1) / 60)
        for _ in range(sub):
            q = s0.body_q.numpy(); v = s0.body_qd.numpy()
            f = np.zeros((model.body_count, 6), np.float32)
            if kind == "squeeze":
                f[top, :3] = [-300.0 * q[top][0] - 3.0 * v[top][0], -300.0 * q[top][1] - 3.0 * v[top][1], -Fi]
            else:
                f[top, 4] = Fi * lever  # torque about +y that closes the face-down pad onto the object (-z at the middle)
            s0.clear_forces(); s0.body_f.assign(f)
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, h); s0, s1 = s1, s0
            q = s0.body_q.numpy(); v = s0.body_qd.numpy()
            if not (np.isfinite(q).all() and np.isfinite(v).all()): return {"status": "diverged", "step": i}
            c = contact_state(solver, model)
            log.append([i, *q[0][:3], *v[0][:3], np.linalg.norm(v[0][3:]), c["n_active"], c["n_backing_active"], c["fn_total"], c["fn_backing"], c["pen_max_mm"], q[top][2]])
        if np.linalg.norm(q[0][:2]) > 0.03: return {"status": "ejected", "step": i, "xy_mm": (q[0][:2] * 1e3).tolist()}
    a = np.array(log); hold = a[a[:, 0] >= 60]
    on = hold[:, 8] > 0
    return {"status": "held", "obj_drift_mm": float(np.linalg.norm(hold[-1, 1:3] - a[0, 1:3]) * 1e3), "obj_speed_peak_mm_s": float(np.abs(hold[:, 4:7]).max() * 1e3),
            "obj_spin_peak_rad_s": float(hold[:, 7].max()), "active_median": float(np.median(hold[:, 8])), "count_changes_per_s": float((np.diff(hold[:, 8]) != 0).sum() / (len(hold) * h)),
            "contact_loss_frac": float((~on).mean()), "backing_frac": float((hold[:, 9] > 0).mean()), "fn_backing_mean_N": float(hold[:, 11].mean()),
            "fn_std_N": float(hold[-120 * sub:, 10].std()), "pen_max_mm": float(hold[:, 12].max()),
            "gap_end_mm": float((hold[-1, 13] - 0.0) * 1e3), "gap_closure_mm": float((a[0, 13] - hold[-1, 13]) * 1e3)}


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    pads = sys.argv[2].split(",") if len(sys.argv) > 2 else list(PADS)
    import mujoco_warp
    out["_meta"] = {"collision": cv.COLLISION, "contact_model": cv.CONTACT_MODEL, "substeps_point": cv.SUBSTEPS, "newton": newton.__version__, "mujoco_warp": getattr(mujoco_warp, "__version__", "?")}
    for pad in pads:
        for mode in os.environ.get("SIT_MODES", "point,hydro").split(","):
            for kind in ("squeeze", "hinge"):
                for obj in ("sphere", "flat", "cylinder15"):
                    for F in (5.0, 20.0):
                        k = f"{kind}|{pad}|{obj}|F{F:g}|{mode}"
                        if k in out: continue
                        out[k] = run(pad, obj, mode, kind, F); print(k, out[k], flush=True)
                        json.dump(out, open(path, "w"), indent=1)
