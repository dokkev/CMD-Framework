"""SiT Study 2, P0 experiments (sparse): contact location, rolling/sliding, transient loading.

Robot-facing questions:
- location: can the hand reliably contact objects near the pad's edge? (and the walk policy's tilted-cylinder state)
- roll:     can the hand move objects smoothly across its surface?
- transient: can the pad take sudden contact without numerical instability or excessive penetration?

Pads: C (half-ellipse), F (rounded flat), W (sine-wave), flat box, bump; split4 (flat box in 4 colliders) as the seam
control in the roll test. Point contact per ``SIT_COLLISION`` / ``SIT_CONTACT_MODEL`` / ``SIT_SUBSTEPS`` (primary:
mujoco, train, 1 in Newton 1.9); hydroelastic always at 4 substeps. Every physics substep is logged with
``study2_contacts.contact_state`` (active contacts only) and the object's momentum balance.

    SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train SIT_SUBSTEPS=1 python study2_dynamic.py out.json [location,roll,transient] [pads]"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import curvature as cv
from study2_contacts import contact_state

MM = 1e-3
PADS = {"C": "half-ellipse (ellipse 4)", "F": "rounded flat (ellipse 6)", "W": "sine-wave (V1W)", "flat": "flat (box)", "bump": "bump", "bump_s6": "bump_s6", "split4": "split4"}
HELD = 10.0
G = np.array([0.0, 0.0, -9.81])


def ke_for(mode):
    return cv.TRAIN_KE if (cv.CONTACT_MODEL == "train" and mode == "point") else cv.KE0


class Sim:
    """One scene with per-substep logging."""
    def __init__(self, pad, obj, mode, **kw):
        self.prof = cv.PROFILES[PADS[pad]]; self.mode = mode
        self.model, self.pipe, self.solver, self.R = cv.scene(self.prof, obj, mode, ke_for(mode), kw.pop("yaw", 0.0), kw.pop("y_off", 0.0), **kw)
        self.s0, self.s1, self.ctl = self.model.state(), self.model.state(), self.model.control(); self.con = self.pipe.contacts()
        self.sub = 4 if mode == "hydro" else cv.SUBSTEPS; self.h = 1 / 240 / self.sub
        self.m = float(self.model.body_mass.numpy()[0]); self.v_prev = self.s0.body_qd.numpy()[0][:3].copy(); self.log = []

    def set_start(self, z, vz):
        """Place the free object at height z moving at vz: the solver reads joint coordinates, so set those and run
        forward kinematics (writing body_q alone does not reach MuJoCo-Warp)."""
        import newton
        jq = self.s0.joint_q.numpy(); jq[2] = z; self.s0.joint_q.assign(jq)
        jqd = self.s0.joint_qd.numpy(); jqd[:6] = 0.0; jqd[2] = vz; self.s0.joint_qd.assign(jqd)
        newton.eval_fk(self.model, self.s0.joint_q, self.s0.joint_qd, self.s0)
        self.v_prev = np.array([0.0, 0.0, vz], float)

    def step(self, force_fn):
        """One 1/240 s step; force_fn(q, v) -> applied force (3,). Returns False on divergence."""
        for _ in range(self.sub):
            q = self.s0.body_q.numpy()[0]; v = self.s0.body_qd.numpy()[0]
            Fa = np.asarray(force_fn(q, v), float)
            self.s0.clear_forces(); self.s0.body_f.assign(np.array([[*Fa, 0, 0, 0]], np.float32))
            self.pipe.collide(self.s0, self.con); self.solver.step(self.s0, self.s1, self.ctl, self.con, self.h); self.s0, self.s1 = self.s1, self.s0
            q = self.s0.body_q.numpy()[0]; v = self.s0.body_qd.numpy()[0]
            if not (np.isfinite(q).all() and np.isfinite(v).all()): return False
            Fc = self.m * (v[:3] - self.v_prev) / self.h - Fa - self.m * G; self.v_prev = v[:3].copy()
            c = contact_state(self.solver, self.model)
            self.log.append([*q[:3], *v[:6], *Fc, c["n_active"], c["n_backing_active"], c["fn_total"], c["fn_backing"], c["normal"][2], c["pen_max_mm"], *Fa])
        return True

    def arr(self):
        return np.array(self.log, float)

    def depth(self, q):
        return (cv.surface_height(self.prof, float(q[1]) / MM if False else 0.0) + self.R * 1e3) - q[2] * 1e3


def guide(xy, k=300.0, c=3.0):
    return lambda q, v: (-k * (q[0] - xy[0]) - c * v[0], -k * (q[1] - xy[1]) - c * v[1])


# ---- contact location ------------------------------------------------------------------------------------------
def location(pad, obj, mode, y_off, loads=(2.0, 5.0, 20.0)):
    s = Sim(pad, obj, mode, y_off=y_off, inertia=HELD)
    gd = guide((0.0, y_off)); out = []
    for F in loads:
        n0 = len(s.log)
        for _ in range(90):
            if not s.step(lambda q, v: (*gd(q, v), -F)): out.append({"F": F, "status": "diverged"}); return out
        a = s.arr()[n0:]; w = a[-30 * s.sub:]
        z = w[:, 2].mean(); top = cv.surface_height(s.prof, y_off)
        st = "fell_through" if z < -0.02 else "held"
        out.append({"F": F, "status": st, "depth_mm": float(top + s.R * 1e3 - z * 1e3), "active": float(np.median(w[:, 12])),
                    "backing_active_frac": float((w[:, 13] > 0).mean()), "fn_backing_N": float(w[:, 15].mean()),
                    "pen_max_mm": float(w[:, 17].max()), "y_mm": float(w[-1, 1] * 1e3)})
        if st != "held": break
    return out


def tilted_cylinder(pad, mode, loads=(5.0, 20.0), tilt=24.0, edge_mm=2.0):
    """The walk policy's through-pad state (A6): cylinder R15 x 70 tilted 24 deg, its lowest rim 2 mm from the pad's
    lateral edge; held indenter."""
    import rim
    P = rim.rim_points(tilt); low = P[np.argmin(P[:, 2])]
    y_off = (cv.HALF[2] - edge_mm * MM) - low[1]; z0 = -low[2] + 0.0005
    s = Sim(pad, "cylinder15", mode, y_off=y_off, inertia=HELD, tilt_deg=tilt, z0=z0, narrow_backing=True)
    gd = guide((0.0, y_off)); out = []
    for F in loads:
        n0 = len(s.log)
        for _ in range(120):
            if not s.step(lambda q, v: (*gd(q, v), -F)): out.append({"F": F, "status": "diverged"}); return out
        w = s.arr()[n0:][-30 * s.sub:]
        st = "fell_through" if w[-1, 2] < z0 - 0.02 else "held"
        out.append({"F": F, "status": st, "sink_mm": float((z0 - w[:, 2].mean()) * 1e3), "active": float(np.median(w[:, 12])),
                    "backing_active_frac": float((w[:, 13] > 0).mean()), "fn_backing_N": float(w[:, 15].mean()), "pen_max_mm": float(w[:, 17].max())})
        if st != "held": break
    return out


# ---- rolling / sliding -----------------------------------------------------------------------------------------
def roll(pad, obj, mode, F=5.0, speed=8 * MM, span=12 * MM, held=False):
    """The object (free to rotate) is dragged along the pad's length by a spring (300 N/m, 3 N s/m) on its centre from x = -12 to +12 mm
    at 8 mm/s under 5 N; a ball and a cylinder (axis across the width) roll, a block would slide."""
    s = Sim(pad, obj, mode, x_off=-span, **({"inertia": HELD} if held else {}))
    k, c = 300.0, 3.0; t = [0]  # explicit drive spring stable at 1/240 s for 30 g (omega dt 0.42); 3000 N/m diverges
    def force(q, v):
        u = max(0.0, t[0] - 120) / 240 * speed; xr = -span + min(u, 2 * span)
        return (k * (xr - q[0]) - c * v[0], -300.0 * q[1] - 3.0 * v[1], -F * min(1.0, (t[0] + 1) / 60))
    n_total = 120 + int(2 * span / speed * 240) + 30
    for i in range(n_total):
        t[0] = i
        if not s.step(force): return {"status": "diverged", "step": i}
        q = s.s0.body_q.numpy()[0]
        if q[2] < -0.02 or abs(q[1]) > 0.03: return {"status": "lost", "step": i}
    a = s.arr()[120 * s.sub:]
    z = a[:, 2]; drive = a[:, 18]; fz = a[:, 11]; n_act = a[:, 12]
    on = n_act > 0; dt = s.h
    return {"status": "ok", "depth_range_mm": float((z.max() - z.min()) * 1e3), "drive_std_N": float(drive.std()), "drive_peak_N": float(np.abs(drive).max()),
            "fn_std_N": float(fz.std()), "fn_peak_N": float(fz.max()), "count_changes_per_s": float((np.diff(n_act) != 0).sum() / (len(a) * dt)),
            "loss_events_per_s": float(((on[1:] == 0) & (on[:-1] == 1)).sum() / (len(a) * dt)), "contact_loss_frac": float((~on).mean()),
            "backing_active_frac": float((a[:, 13] > 0).mean()), "vz_peak_mm_s": float(np.abs(a[:, 5]).max() * 1e3),
            "x_end_mm": float(a[-1, 0] * 1e3), "active_median": float(np.median(n_act))}


def slide(pad, obj, mode, F):
    """Sliding: the object's orientation held (it cannot roll), dragged along the length as in ``roll``; stick-slip,
    drive and normal force fluctuation, chatter. Also reports the object's x-speed fluctuation."""
    r = roll(pad, obj, mode, F=F, held=True)
    return r


# ---- transient -------------------------------------------------------------------------------------------------
def transient(pad, obj, mode, kind, F=5.0):
    """step: 5 N applied at once on an object resting 0.3 mm above the face; approach v: the object starts 2 mm above
    and moves down at v (0.1 or 0.3 m/s) under the same constant 5 N. Held indenter."""
    s = Sim(pad, obj, mode, inertia=HELD)
    R = s.R
    if kind != "step":
        s.set_start(R + 2 * MM, -float(kind))
    gd = guide((0.0, 0.0))
    for i in range(240):
        if not s.step(lambda q, v: (*gd(q, v), -F)): return {"status": "diverged", "step": i}
    a = s.arr(); d = (R - a[:, 2]) * 1e3; final = d[-60 * s.sub:].mean()
    ipk = int(np.argmax(d)); peak = float(d[ipk])
    settled = np.where(np.abs(d[ipk:] - final) > 0.02)[0]
    t_settle = float((ipk + (settled[-1] + 1 if len(settled) else 0)) * s.h * 1e3)
    return {"status": "fell_through" if final > 10 else "ok", "peak_depth_mm": peak, "final_depth_mm": float(final), "overshoot_mm": float(peak - final),
            "settle_ms": t_settle, "backing_active_frac": float((a[:, 13] > 0).mean()), "fn_backing_peak_N": float(a[:, 15].max()),
            "fz_peak_N": float(a[:, 11].max()), "pen_max_mm": float(a[:, 17].max()), "active_median": float(np.median(a[:, 12]))}


if __name__ == "__main__":
    path = sys.argv[1]; out = json.load(open(path)) if os.path.exists(path) else {}
    exps = sys.argv[2].split(",") if len(sys.argv) > 2 else ["location", "roll", "transient"]
    pads = sys.argv[3].split(",") if len(sys.argv) > 3 else ["C", "F", "W", "flat", "bump"]
    import newton, mujoco_warp
    out["_meta"] = {"collision": cv.COLLISION, "contact_model": cv.CONTACT_MODEL, "substeps_point": cv.SUBSTEPS, "newton": newton.__version__, "mujoco_warp": getattr(mujoco_warp, "__version__", "?")}
    def save(): json.dump(out, open(path, "w"), indent=1)
    for exp in exps:
        for pad in pads + (["split4"] if exp in ("roll", "slide") and "split4" not in pads else []):
            for mode in os.environ.get("SIT_MODES", "point,hydro").split(","):
                if exp == "location":
                    for obj in ("sphere", "flat"):
                        for tag, y in (("centre", 0.0), ("off6", 6 * MM), ("edge2", 7.5 * MM)):
                            k = f"location|{pad}|{obj}|{tag}|{mode}"
                            if k in out: continue
                            out[k] = location(pad, obj, mode, y); print(k, out[k], flush=True); save()
                    k = f"location|{pad}|tilted_cylinder|edge2|{mode}"
                    if k not in out: out[k] = tilted_cylinder(pad, mode); print(k, out[k], flush=True); save()
                elif exp == "roll":
                    for obj in ("sphere", "cylinder15"):  # cylinder15: the walk task's R15 x 70 mm cylinder (an R5 x 16 mm one sinks through a flat box in MuJoCo-Warp collision when free to rotate)
                        k = f"roll|{pad}|{obj}|{mode}"
                        if k in out: continue
                        out[k] = roll(pad, obj, mode); print(k, out[k], flush=True); save()
                elif exp == "slide":
                    for obj in ("flat", "cylinder15"):
                        for F in (1.0, 2.0):  # friction 1.3: 1.3-2.6 N, below the drive spring's 7.2 N, so the object slides (at 5 and 20 N it mostly stuck)
                            k = f"slide|{pad}|{obj}|F{F:g}|{mode}"
                            if k in out: continue
                            out[k] = slide(pad, obj, mode, F); print(k, out[k], flush=True); save()
                elif exp == "transient":
                    for obj in ("sphere", "flat"):
                        for kind in ("step", 0.1, 0.3):
                            k = f"transient|{pad}|{obj}|{kind}|{mode}"
                            if k in out: continue
                            out[k] = transient(pad, obj, mode, kind); print(k, out[k], flush=True); save()
