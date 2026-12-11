"""SiT Study 2, E2.1–E2.2 (sparse): calibration generalization under constrained indentation, P vs H in one engine.

Held indenter (lateral position guided at 300 N/m, orientation held by a large rotational inertia), loads 2, 5, 20 N,
objects sphere R10, cylinder R5 x 16 mm across and along the pad, 10 mm cube, 10 mm square bar 70 mm long.
Pads C (half-ellipse), F (rounded flat), W (sine-wave), and the flat box as a control.

- H: Newton hydroelastic (pad 1e9, object and backing 1e11 Pa/m), 4 substeps per 1/240 s (its stable setting).
- P nominal: MuJoCo-Warp collision with the training contact model (``SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train``),
  1/240 s steps, ke = (1/0.012)^2.
- P calibrated: one ke per pad, fitted on the sphere at 5 N to the same pad's H depth (5 iterations), then frozen;
  and the calibrated ke x 0.5 and x 2 (sensitivity).

Depth: from the nominal face (crest tops for W), mean of the last 30 of 90 steps per load. Run with Newton 1.9:
    SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train python study2_calibration.py out.json
(the same command with the Isaac Lab environment's python gives the MuJoCo-Warp 3.12 check)."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv

PADS = {"C": "half-ellipse (ellipse 4)", "F": "rounded flat (ellipse 6)", "W": "sine-wave (V1W)", "flat": "flat (box)", "bump": "bump"}
OBJECTS = {"sphere": ("sphere", 0.0), "cylinder_across": ("cylinder", 0.0), "cylinder_along": ("cylinder", 90.0),
           "cube": ("flat", 0.0), "bar": ("bar10", 0.0)}
LOADS = (2.0, 5.0, 20.0)
HELD = 10.0


def press(pad, oname, mode, ke):
    prof = cv.PROFILES[PADS[pad]]; obj, yaw = OBJECTS[oname]
    model, pipe, solver, R = cv.scene(prof, obj, mode, ke, yaw, 0.0, inertia=HELD)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    sub = 4 if mode == "hydro" else cv.SUBSTEPS; h = 1 / 240 / sub; out = []
    for F in LOADS:
        zs, ns = [], []
        for i in range(90):
            for _ in range(sub):
                q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]; fl = -300.0 * q[:2] - 3.0 * v[:2]
                s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -F, 0, 0, 0]], np.float32))
                pipe.collide(s0, con); solver.step(s0, s1, ctl, con, h); s0, s1 = s1, s0
            zs.append(s0.body_q.numpy()[0][2]); ns.append(int(solver.mjw_data.nacon.numpy()[0]))
        z = np.array(zs[-30:])
        if not np.isfinite(z).all() or abs(z.mean()) > 0.05: out.append({"F": F, "lost": True}); break
        depth = (cv.surface_height(prof, 0.0) + R * 1e3) - z.mean() * 1e3
        out.append({"F": F, "lost": False, "depth_mm": float(depth), "std_mm": float(z.std() * 1e3), "contacts": float(np.median(ns[-30:]))})
    return out


def depth_at(res, F):
    for p in res:
        if p["F"] == F and not p["lost"]: return p["depth_mm"]
    return None


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    meta = {"collision": cv.COLLISION, "contact_model": cv.CONTACT_MODEL, "substeps_point": cv.SUBSTEPS}
    import newton, mujoco_warp; meta.update(newton=newton.__version__, mujoco_warp=getattr(mujoco_warp, "__version__", "?"))
    out["_meta"] = meta
    pads = sys.argv[2].split(",") if len(sys.argv) > 2 else list(PADS)
    ke0 = cv.TRAIN_KE if cv.CONTACT_MODEL == "train" else cv.KE0
    for pad in pads:
        rec = out.setdefault(pad, {})
        if "hydro" not in rec and cv.COLLISION != "skip_hydro":
            rec["hydro"] = {o: press(pad, o, "hydro", ke0) for o in OBJECTS}
            json.dump(out, open(path, "w"), indent=1)
        rec["nominal"] = {o: press(pad, o, "point", ke0) for o in OBJECTS}
        json.dump(out, open(path, "w"), indent=1)
        target = depth_at(rec["hydro"]["sphere"], 5.0) if "hydro" in rec else None
        ke, ok = ke0, target is not None and target > 0
        for _ in range(5 if ok else 0):
            d5 = depth_at(press(pad, "sphere", "point", ke), 5.0)
            if d5 is None or d5 <= 0: ok = False; break
            ke *= d5 / target
        rec["ke_calibrated"] = ke if ok else None
        if ok:
            for tag, f in (("calibrated", 1.0), ("calibrated_x0.5", 0.5), ("calibrated_x2", 2.0)):
                rec[tag] = {o: press(pad, o, "point", ke * f) for o in OBJECTS}
                json.dump(out, open(path, "w"), indent=1)
        def row(kind):
            if kind not in rec: return "-"
            cell = lambda p: "L" if p["lost"] else "%.2f" % p["depth_mm"]
            return " ".join(o + ":" + ",".join(cell(p) for p in rec[kind][o]) for o in OBJECTS)
        print(pad, "| ke_cal", None if not ok else round(ke), "| H", row("hydro"), "| P-cal", row("calibrated"), flush=True)
        json.dump(out, open(path, "w"), indent=1)
