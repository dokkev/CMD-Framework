"""Stay in Touch P0.2 (Track B): an isolated pad, smooth or textured, under normal indentation and torsion, with
point contact (default stiffness, and one stiffness calibrated on one case) and hydroelastic contact.

Pad: 40 x 19 mm, 4 mm thick, face at z = 0, static. Texture: spherical caps of height h on a square grid of pitch
p, cap base radius 0.4 p, cap tops at z = 0 (the base face at z = -h). In a simulator a "virtual multipoint"
representation of a smooth pad and a physical texture with the same collision geometry are the same scene; they
differ only in which physical reference they are compared to. Torsional and rolling friction coefficients are 0,
so a resisting moment can only come from the spread of the contacts.

Run with Newton 1.9 (/home/dk/workspace/newton_latest/.venv/bin/python texture.py out.json)."""
import json, sys, time
import numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
from scipy.spatial.transform import Rotation as Rn
wp.config.quiet = True
MM = 1e-3; L, W, T = 40 * MM, 19 * MM, 4 * MM
LAT_K, LAT_C = 300.0, 3.0  # the indenter is guided laterally (x, y) like a test machine's
KE0 = 6.9e3  # the training contact model's effective stiffness (contact_model.py)

def scene(tex, obj, mode, ke=KE0, mu=1.3):
    hydro = mode == "hydro"
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    def cfg(kind):
        c = newton.ModelBuilder.ShapeConfig(mu=mu if kind == "pad" else 0.5, ke=ke, kd=2 * np.sqrt(ke * 0.03), gap=0.001, margin=0.0, density=1.0, mu_torsional=0.0, mu_rolling=0.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = 1e9 if kind == "pad" else 1e11; c.sdf_max_resolution = 64; c.sdf_narrow_band_range = (-0.006, 0.006)
        return c
    nb = 0
    if tex is None:
        b.add_shape_box(-1, xform=wp.transform((0, 0, -T / 2), wp.quat_identity()), hx=L / 2, hy=W / 2, hz=T / 2, cfg=cfg("pad"))
    else:
        h, p = tex; a = 0.4 * p; r = (a * a + h * h) / (2 * h)
        b.add_shape_box(-1, xform=wp.transform((0, 0, -h - (T - h) / 2), wp.quat_identity()), hx=L / 2, hy=W / 2, hz=(T - h) / 2, cfg=cfg("pad"))
        for x in np.arange(-np.floor(L / 2 / p) * p, L / 2 + 1e-9, p):  # a cap under the indenter's centre
            for y in np.arange(-np.floor(W / 2 / p) * p, W / 2 + 1e-9, p):
                b.add_shape_sphere(-1, xform=wp.transform((x, y, -r), wp.quat_identity()), radius=r, cfg=cfg("pad")); nb += 1
    oc = cfg("obj"); q = wp.quat_identity()
    if obj == "sphere": R = 10 * MM; z = R
    elif obj == "cylinder": R = 5 * MM; z = R
    elif obj == "flat": R = 5 * MM; z = R
    else: R = 5 * MM; z = R * np.sqrt(2); q = wp.quat_from_axis_angle(wp.vec3(0, 1, 0), np.pi / 4)
    body = b.add_body(xform=wp.transform((0.0, 0, z + 0.0003), q))
    if obj == "sphere": b.add_shape_sphere(body, radius=R, cfg=oc)
    elif obj == "cylinder": b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=8 * MM, cfg=oc)
    else: b.add_shape_box(body, hx=R, hy=R if obj == "flat" else 8 * MM, hz=R, cfg=oc)
    m = 0.030; I = 0.4 * m * R * R
    b.body_mass[body] = m; b.body_inv_mass[body] = 1 / m; b.body_inertia[body] = wp.mat33(I, 0, 0, 0, I, 0, 0, 0, I); b.body_inv_inertia[body] = wp.mat33(1 / I, 0, 0, 0, 1 / I, 0, 0, 0, 1 / I)
    model = b.finalize()
    pipe = newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=3000, nconmax=1000, iterations=20, ls_iterations=50, impratio=10.0)
    return model, pipe, solver, z, nb

def nacon(solver): return int(solver.mjw_data.nacon.numpy()[0])

def indent(tex, obj, mode, loads, ke=KE0, dt=1 / 240, sub=4, hold=90):
    """Depth [mm] at each load (stepped up), active contacts, and the wall time per physics step."""
    model, pipe, solver, z0, nb = scene(tex, obj, mode, ke)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    out, t_phys, n_phys = [], 0.0, 0
    for F in loads:
        zs, ns = [], []
        for i in range(hold):
            for _ in range(sub):
                q_ = s0.body_q.numpy()[0]; v_ = s0.body_qd.numpy()[0]; fl = -LAT_K * q_[:2] - LAT_C * v_[:2]  # guided: x, y held
                s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -F, 0, 0, 0]], np.float32))
                wp.synchronize(); t0 = time.perf_counter(); pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); wp.synchronize(); t_phys += time.perf_counter() - t0; n_phys += 1
                s0, s1 = s1, s0
            q = s0.body_q.numpy()[0]; zs.append(q[2]); ns.append(nacon(solver))
        z = np.array(zs[-30:])
        if not np.isfinite(z).all() or abs(z0 - z.mean()) > 0.02: out.append(None); break
        out.append({"F": F, "depth_mm": float((z0 - z.mean()) * 1e3), "std_mm": float(z.std() * 1e3), "contacts": float(np.median(ns[-30:]))})
    return {"points": out, "bumps": nb, "us_per_step": 1e6 * t_phys / max(n_phys, 1)}

def torsion(tex, obj, mode, F=5.0, rate=0.05, ke=KE0, dt=1 / 240, sub=4):
    """Normal load F, then a torque about the normal ramped at ``rate`` [N m/s]: the torque at which the object has
    turned 2 deg (breakaway) and the torque-rotation trace."""
    model, pipe, solver, z0, nb = scene(tex, obj, mode, ke)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    tr = []
    for i in range(600):
        Tz = 0.0 if i < 120 else rate * (i - 120) * dt
        for _ in range(sub):
            q_ = s0.body_q.numpy()[0]; v_ = s0.body_qd.numpy()[0]; fl = -LAT_K * q_[:2] - LAT_C * v_[:2]
            s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -min(F, F * (i + 1) / 60), 0, 0, Tz]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]
        if not np.isfinite(q).all(): return {"lost": True}
        yaw = np.degrees(Rn.from_quat(q[3:]).as_euler("xyz")[2]); tr.append((Tz, yaw, nacon(solver)))
    tr = np.array(tr); moved = np.flatnonzero(np.abs(tr[:, 1]) > 2.0)
    Tb = float(tr[moved[0], 0]) if len(moved) else None
    return {"lost": False, "breakaway_Nm": Tb, "arm_mm": (Tb / (1.3 * F) * 1e3) if Tb else None, "contacts": float(np.median(tr[100:120, 2])), "trace": tr[::10].round(5).tolist()}

if __name__ == "__main__":
    LOADS = (1.0, 2.0, 5.0, 10.0, 20.0)
    TEX = {"smooth": None, "h0.4_p8": (0.4 * MM, 8 * MM), "h0.4_p4": (0.4 * MM, 4 * MM), "h0.8_p8": (0.8 * MM, 8 * MM), "h0.2_p4": (0.2 * MM, 4 * MM), "h1.2_p12": (1.2 * MM, 12 * MM)}
    out = {}
    for name, tex in TEX.items():
        for obj in ("sphere", "cylinder", "flat", "edge"):
            for mode in ("point", "hydro"):
                k = f"indent_{name}_{obj}_{mode}"; out[k] = indent(tex, obj, mode, LOADS)
                pts = out[k]["points"]; print(k, [None if p is None else (p["depth_mm"].__round__(3), p["contacts"]) for p in pts], f"{out[k]['us_per_step']:.0f} us/step", flush=True)
        for obj in ("flat", "sphere"):
            for mode in ("point", "hydro"):
                k = f"torsion_{name}_{obj}_{mode}"; out[k] = torsion(tex, obj, mode)
                print(k, {kk: v for kk, v in out[k].items() if kk != "trace"}, flush=True)
    json.dump(out, open(sys.argv[1], "w"), indent=1)
