"""SiT Study 2 (exploratory): load-angle sweep. A7 loaded every object straight down (-z) with a lateral spring
holding it in place, the condition a flat pad should favour. Here the load is tilted by theta from the normal and
nothing but contact resists its tangential part: no lateral spring or guide.

Physically expected response (pad friction 1.3): an object stays where it is for tan(theta) < 1.3 (theta < 52 deg)
on a flat face, and slides beyond. On a crowned face the local slope adds to or subtracts from theta, so a real
object can also slide toward the edge; that is a physical response, not a failure.

Profiles: flat box, rounded flat (ellipse 6), full half-ellipse (set B), each at its A5-calibrated point-contact
stiffness, and hydroelastic as the model reference. Objects: sphere R10, cylinder R5 (axis along the pad's length),
10 mm block. Load: 5 and 20 N at theta 0, 15, 30, 45, 60 deg, tilted across the width (y-z, the crowned direction)
or along the length (x-z, where the three profiles are identical: a control). The object's orientation is held
by a very large rotational inertia (HELD_INERTIA, so the solver itself treats rotation as blocked; resetting the
orientation after each step would discard the friction impulse the solver assigned to rotation), its translation is
free, as an indenter on a load frame: a 10 mm cube pushed through its
centre at 45 deg is at the tipping limit, and holding the orientation keeps tipping and rolling out of a contact
test. Ramp 60 steps, hold 240 steps
(dt 1/240 s, 4 substeps).

Recorded per physics substep (SiT Study 0 measurands): contact count, the contact force on the object, body velocity
and position. The contact resultant comes from the object's momentum balance, F_c = m dv/dt - F_applied - m g, exact
in the window mean and independent of how the solver stores its rows; the solver's own normal rows give only the
force-weighted contact normal (a diagnostic). Summaries: contact retention (fraction of loaded
substeps with contact), deepest pad overlap and backing contact, the hold-window resultant and force-weighted normal
direction, sliding distance, contact on/off switches. Run with Newton 1.9 (angle_sweep.py out.json [profiles]; subsets via SWEEP_PLANES, SWEEP_OBJECTS, SWEEP_LOADS,
SWEEP_ANGLES, comma-separated)."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv

CAL = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "curvature.json")))
PROFILES = ["flat (box)", "rounded flat (ellipse 6)", "half-ellipse (ellipse 4)", "sine-wave (V1W)"]
OBJECTS = {"sphere": ("sphere", 0.0), "cylinder": ("cylinder", 90.0), "block": ("flat", 0.0)}  # (curvature object, yaw)
ANGLES = (0, 15, 30, 45, 60)
LOADS = (5.0, 20.0)
HELD_INERTIA = 10.0  # kg m^2: about 1e7 times the 10 mm cube's
PLANES = ("width", "length")


def contact_force_on_object(solver, g2s, obj_shape):
    """Sum of the contact forces on the object [N] (world), force-weighted mean normal (pointing into the object),
    count, and whether any contact is with the backing (shape 1)."""
    d = solver.mjw_data; n = int(d.nacon.numpy()[0])
    if n == 0: return np.zeros(3), np.zeros(3), 0, False
    adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
    f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
    frame = d.contact.frame.numpy()[:n]; geom = d.contact.geom.numpy()[:n]; dim = d.contact.dim.numpy()[:n]
    F = np.zeros(3); N = np.zeros(3); back = False
    for k in range(n):
        s = [int(g2s[g]) for g in geom[k]]
        if obj_shape not in s: continue
        sign = 1.0 if s[1] == obj_shape else -1.0  # the frame's normal points from geom 1 to geom 2
        loc = np.array([f[adr[k]], f[adr[k] + 1] if dim[k] >= 3 else 0.0, f[adr[k] + 2] if dim[k] >= 3 else 0.0])
        F += sign * (loc[0] * frame[k][0] + loc[1] * frame[k][1] + loc[2] * frame[k][2])
        N += sign * loc[0] * frame[k][0]
        back |= 1 in s
    return F, N, n, back


def run(pname, oname, theta, F, plane, mode, dt=1 / 240, sub=None, ramp=60, hold=240):
    prof = cv.PROFILES[pname]; obj, yaw = OBJECTS[oname]
    if cv.CONTACT_MODEL == "train": ke = cv.TRAIN_KE  # the training model's own stiffness (what RL uses)
    else: ke = CAL[pname]["ke_calibrated"] if mode == "point" else cv.KE0
    if sub is None: sub = 4 if mode == "hydro" else cv.SUBSTEPS
    model, pipe, solver, R = cv.scene(prof, obj, mode, ke, yaw, 0.0, inertia=HELD_INERTIA)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    g2s = solver.mjc_geom_to_newton_shape.numpy(); g2s = g2s[0] if g2s.ndim == 2 else g2s
    obj_shape = model.shape_count - 1
    th = np.radians(theta); u = np.array([0.0, np.sin(th), -np.cos(th)]) if plane == "width" else np.array([np.sin(th), 0.0, -np.cos(th)])
    q0 = s0.body_q.numpy()[0][:3].copy(); rec = []; m = 0.030; h_ = dt / sub; g = np.array([0.0, 0.0, -9.81])
    v_prev = s0.body_qd.numpy()[0][:3].copy()
    for i in range(ramp + hold):
        Fv = F * min(1.0, (i + 1) / ramp) * u
        for _ in range(sub):
            s0.clear_forces(); s0.body_f.assign(np.array([[*Fv, 0, 0, 0]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, h_); s0, s1 = s1, s0
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]
            if not np.isfinite(q).all() or not np.isfinite(v).all(): return {"lost": True, "status": "diverged", "step": i, "F_at_loss": float(F * min(1.0, (i + 1) / ramp))}
            Fc = m * (v[:3] - v_prev) / h_ - Fv - m * g; v_prev = v[:3].copy()
            _, Nc, nc, back = contact_force_on_object(solver, g2s, obj_shape)
            rec.append((i, *q[:3], *v[:6], *Fc, *Nc, nc, back))
        if abs(q[2]) > 0.05 or np.linalg.norm(q[:2]) > 0.06: break  # fell through or far off the pad
    r = np.array(rec, float); loaded = r[:, 0] >= ramp
    h = r[loaded]
    if len(h) == 0: return {"lost": True, "status": "left_pad" if abs(r[-1, 3]) <= 0.05 else "fell_through", "step": int(r[-1, 0]),
                            "F_at_loss": float(F * min(1.0, (r[-1, 0] + 1) / ramp))}
    pos = h[:, 1:4]; Fc = h[:, 10:13]; Nc = h[:, 13:16]; nc = h[:, 16]; back = h[:, 17] > 0
    top = cv.surface_height(prof, float(pos[-1, 1])) * 1e-3
    depth = (top + R) - pos[:, 2]  # sphere/cylinder/block: lowest point below the undeformed surface at its position
    Fm = Fc.mean(0); Nm = Nc.mean(0)
    on = nc > 0
    status = "fell_through" if abs(r[-1, 3]) > 0.05 else ("left_pad" if np.linalg.norm(r[-1, 1:3]) > 0.06 else "held")
    return {"lost": False, "status": status, "fell": bool(abs(r[-1, 3]) > 0.05), "steps_done": int(r[-1, 0]) + 1,
            "retention": float(on.mean()), "switches_per_s": float(np.abs(np.diff(on.astype(int))).sum() / (len(on) * dt / sub)),
            "contacts_median": float(np.median(nc)), "count_changes_per_s": float((np.diff(nc) != 0).sum() / (len(nc) * dt / sub)),
            "depth_max_mm": float(depth.max() * 1e3), "depth_end_mm": float(depth[-1] * 1e3), "backing": float(back.mean()),
            "slide_mm": float(np.linalg.norm(pos[-1, :2] - q0[:2]) * 1e3), "y_end_mm": float(pos[-1, 1] * 1e3), "x_end_mm": float(pos[-1, 0] * 1e3),
            "speed_end_mm_s": float(np.linalg.norm(h[-1, 4:7]) * 1e3),
            "F_contact_mean": Fm.tolist(), "F_contact_std_N": float(np.sqrt((np.linalg.norm(Fc - Fm, axis=1) ** 2).mean())),
            "F_expected_static": (-(F * u) - m * g).tolist(),
            "normal_mean": (Nm / max(np.linalg.norm(Nm), 1e-12)).tolist(), "F_applied": (F * u).tolist()}


def angle(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    return float(np.degrees(np.arccos(np.clip(a @ b / (na * nb), -1, 1)))) if na > 1e-9 and nb > 1e-9 else None


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    only = sys.argv[2].split(",") if len(sys.argv) > 2 and sys.argv[2] else None
    pick = lambda name, default: [type(default[0])(v) for v in os.environ[name].split(",")] if os.environ.get(name) else list(default)
    planes, objects, loads, angles = pick("SWEEP_PLANES", PLANES), pick("SWEEP_OBJECTS", list(OBJECTS)), pick("SWEEP_LOADS", LOADS), pick("SWEEP_ANGLES", ANGLES)
    for plane in planes:
        for pname in PROFILES:
            if only and pname not in only: continue
            for oname in objects:
                for F in loads:
                    for theta in angles:
                        for mode in os.environ.get("SIT_MODES", "point,hydro").split(","):
                            k = f"{plane}|{pname}|{oname}|F{F:g}|{theta}|{mode}"
                            if k in out: continue
                            r = run(pname, oname, theta, F, plane, mode); out[k] = r
                            print(k, f"LOST {r['status']} step {r['step']}" if r["lost"] else f"{r['status']} " + f"ret {r['retention']:.2f} n {r['contacts_median']:.0f} depth {r['depth_max_mm']:.2f} back {r['backing']:.2f} slide {r['slide_mm']:.1f} fell {r['fell']} Fdir {angle(r['F_contact_mean'], r['F_expected_static'])}", flush=True)
                            json.dump(out, open(path, "w"), indent=1)
