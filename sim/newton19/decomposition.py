"""Traverse: friction 0.05 on every shape, so the drag does not tip the object (the normal response across the
seams is what is measured; friction across seams is a separate test).

Stay in Touch P0.1 (Track C): one flat pad, the same outer geometry, represented by 1, 2, 4 or 8 adjacent convex
colliders on one static body. An object is pressed with an external normal force at a collider's middle or on a
seam (static), or dragged across the seams under a constant normal force (traverse). Point contact (Newton's
collision pipeline, MuJoCo solver) and hydroelastic contact (pad 1e9 Pa/m, object 1e11 Pa/m).

Run with Newton 1.9 (/home/dk/workspace/newton_latest/.venv/bin/python decomposition.py out.json)."""
import json, sys, time
import numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
from scipy.spatial.transform import Rotation as Rn
wp.config.quiet = True
MM = 1e-3; L, W, T = 40 * MM, 19 * MM, 4 * MM  # pad length (x), width (y), thickness; face at z = 0

def scene(n, obj, mode, x0, held=False, right=None):
    """``right``: material overrides for the colliders with x > 0 (C4: a pad next to a stiffer or slipperier part),
    e.g. {"ke": 6.9e4, "mu": 0.5}."""
    hydro = mode == "hydro"
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    def cfg(kind, over=None):
        o = over or {}
        c = newton.ModelBuilder.ShapeConfig(mu=o.get("mu", 0.05 if held else 1.3 if kind == "pad" else 0.5), ke=o.get("ke", 6.9e3), kd=o.get("kd", 1.7e2), gap=0.001, margin=0.0, density=1.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = o.get("kh", 1e9 if kind == "pad" else 1e11); c.sdf_max_resolution = 64; c.sdf_narrow_band_range = (-0.006, 0.006)
        return c
    for i in range(n):
        xa, xb = -L / 2 + i * L / n, -L / 2 + (i + 1) * L / n
        b.add_shape_box(-1, xform=wp.transform(((xa + xb) / 2, 0, -T / 2), wp.quat_identity()), hx=(xb - xa) / 2, hy=W / 2, hz=T / 2, cfg=cfg("pad", right if (right and xa >= 0) else None))
    b.add_shape_box(-1, xform=wp.transform((0, 0, -T - 5 * MM), wp.quat_identity()), hx=L / 2 + 0.01, hy=W / 2 + 0.01, hz=5 * MM, cfg=cfg("rigid"))
    q = wp.quat_identity(); oc = cfg("obj")
    if obj == "sphere": R = 10 * MM; z = R
    elif obj == "cylinder": R = 5 * MM; z = R
    elif obj == "flat": R = 5 * MM; z = R
    else: R = 5 * MM; z = R * np.sqrt(2); q = wp.quat_from_axis_angle(wp.vec3(0, 1, 0), np.pi / 4)  # edge down, edge along y
    body = b.add_body(xform=wp.transform((x0, 0, z + 0.0003), q))
    if obj == "sphere": b.add_shape_sphere(body, radius=R, cfg=oc)
    elif obj == "cylinder": b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=8 * MM, cfg=oc)
    else: b.add_shape_box(body, hx=R, hy=8 * MM, hz=R, cfg=oc)
    m = 0.030; I = 0.4 * m * R * R
    b.body_mass[body] = m; b.body_inv_mass[body] = 1 / m; b.body_inertia[body] = wp.mat33(I, 0, 0, 0, I, 0, 0, 0, I); b.body_inv_inertia[body] = wp.mat33(1 / I, 0, 0, 0, 1 / I, 0, 0, 0, 1 / I)
    model = b.finalize()
    pipe = newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=1500, nconmax=600, iterations=20, ls_iterations=50, impratio=10.0)
    return model, pipe, solver, z

def contacts_now(solver):
    d = solver.mjw_data; n = int(d.nacon.numpy()[0])
    if n == 0: return 0, 0.0, np.zeros(0)
    adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
    f = d.efc.force.numpy(); fn = (f[0, adr] if f.ndim == 2 else f[adr])
    return n, float(fn.sum()), fn

def run(n, obj, mode, F, x0, traverse=False, dt=1 / 240, sub=4, right=None):
    model, pipe, solver, z0 = scene(n, obj, mode, x0, held=traverse, right=right)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    steps = 600 if traverse else 300
    rec = []; t0 = time.perf_counter(); q0 = s0.body_q.numpy()[0].copy()
    for i in range(steps):
        Fz = -min(F, F * (i + 1) / 60.0)
        xr = x0 + (0.0 if not traverse or i < 120 else min(24 * MM, 8 * MM * (i - 120) * dt))
        for _ in range(sub):
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]
            fx = 3000.0 * (xr - q[0]) - 30.0 * v[0] if traverse else 0.0
            s0.clear_forces(); s0.body_f.assign(np.array([[fx, 0.0, Fz, 0.0, 0.0, 0.0]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]; nc, fsum, _ = contacts_now(solver)
        tilt = np.degrees(Rn.from_quat(q[3:]).magnitude()) if obj != "edge" else abs(np.degrees(Rn.from_quat(q[3:]).as_rotvec()[1]) - 45.0)
        rec.append((q[0] * 1e3, (z0 - q[2]) * 1e3, nc, fsum, fx, tilt))
    wall = time.perf_counter() - t0
    r = np.array(rec)
    if not np.isfinite(r).all() or abs(r[-1, 1]) > 30: return {"lost": True, "wall_s": wall}
    if not traverse:
        s = r[-60:]
        return {"lost": False, "depth_mm": float(s[:, 1].mean()), "depth_std_mm": float(s[:, 1].std()), "contacts": float(np.median(s[:, 2])), "fn_sum_N": float(s[:, 3].mean()),
                "drift_mm": float(s[-1, 0] - x0 * 1e3), "tilt_deg": float(s[:, 5].mean()), "wall_s": wall}
    s = r[150:]
    return {"lost": False, "depth_mean_mm": float(s[:, 1].mean()), "depth_range_mm": float(s[:, 1].max() - s[:, 1].min()), "depth_jump_max_mm": float(np.abs(np.diff(s[:, 1])).max()),
            "drive_mean_N": float(s[:, 4].mean()), "drive_std_N": float(s[:, 4].std()), "contacts_min": int(s[:, 2].min()), "contacts_max": int(s[:, 2].max()),
            "fn_sum_std_N": float(s[:, 3].std()), "tilt_max_deg": float(s[:, 5].max()), "x_trace": s[::6, 0].round(2).tolist(), "depth_trace": s[::6, 1].round(4).tolist(), "wall_s": wall}

if __name__ == "__main__":
    out = {}
    for mode in ("point", "hydro"):
        for obj in ("sphere", "cylinder", "flat", "edge"):
            for n in (1, 2, 4, 8):
                for F in (5.0, 20.0):
                    for where, x0 in (("mid", -2.5 * MM), ("seam", 0.0)):
                        k = f"static_{mode}_{obj}_n{n}_F{F:g}_{where}"; out[k] = run(n, obj, mode, F, x0)
                        r = out[k]; print(k, "LOST" if r["lost"] else f"depth {r['depth_mm']:.3f} contacts {r['contacts']:.0f} fn {r['fn_sum_N']:.2f} drift {r['drift_mm']:.2f} tilt {r['tilt_deg']:.2f}", flush=True)
                k = f"traverse_{mode}_{obj}_n{n}_F5"; out[k] = run(n, obj, mode, 5.0, -12 * MM, traverse=True)
                r = out[k]; print(k, "LOST" if r["lost"] else f"depth {r['depth_mean_mm']:.3f} range {r['depth_range_mm']:.3f} jump {r['depth_jump_max_mm']:.3f} drive {r['drive_mean_N']:.2f}+-{r['drive_std_N']:.2f} contacts {r['contacts_min']}-{r['contacts_max']} tilt {r['tilt_max_deg']:.1f}", flush=True)
    json.dump(out, open(sys.argv[1], "w"), indent=1)

def probe(n, obj, mode, F, x0, steps=120, dt=1 / 240, sub=4):
    """C3: every active contact (position, normal, depth, normal force, which collider) at chosen steps, and the
    object's position: where a lateral push near a seam comes from."""
    model, pipe, solver, z0 = scene(n, obj, mode, x0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    g2s = solver.mjc_geom_to_newton_shape.numpy(); rec = []
    for i in range(steps):
        Fz = -min(F, F * (i + 1) / 60.0)
        for _ in range(sub):
            s0.clear_forces(); s0.body_f.assign(np.array([[0.0, 0.0, Fz, 0.0, 0.0, 0.0]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        d = solver.mjw_data; nc = int(d.nacon.numpy()[0]); q = s0.body_q.numpy()[0]
        adr = d.contact.efc_address.numpy()[:nc]; adr = adr[:, 0] if adr.ndim == 2 else adr
        f = d.efc.force.numpy(); fn = (f[0, adr] if f.ndim == 2 else f[adr]) if nc else np.zeros(0)
        geom = d.contact.geom.numpy()[:nc]; shape = g2s[0, geom] if g2s.ndim == 2 else g2s[geom]
        cs = [{"pos_mm": (d.contact.pos.numpy()[k] * 1e3).round(3).tolist(), "normal": d.contact.frame.numpy()[k][0].round(4).tolist(),
               "dist_mm": float(d.contact.dist.numpy()[k] * 1e3), "fn_N": float(fn[k]), "shapes": shape[k].tolist()} for k in range(nc)]
        rec.append({"step": i, "x_mm": float(q[0] * 1e3), "depth_mm": float((z0 - q[2]) * 1e3), "contacts": cs})
    return rec

def roll(n, obj, mode, F=5.0, dt=1 / 240, sub=4):
    """P0.2: the object dragged at its centre with the pads' friction (1.3), so a sphere or cylinder rolls across the
    seams, forth and back (x from -12 to +12 mm and back at 8 mm/s). Normal force, drive force and height per step."""
    model, pipe, solver, z0 = scene(n, obj, mode, -12 * MM)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); rec = []
    for i in range(900):
        Fz = -min(F, F * (i + 1) / 60.0); u = max(0, i - 120) * dt * 8 * MM
        xr = -12 * MM + (min(u, 24 * MM) if u <= 24 * MM else max(0.0, 48 * MM - u))
        for _ in range(sub):
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]; fx = 3000.0 * (xr - 12 * MM * 0 - q[0]) - 30.0 * v[0]
            s0.clear_forces(); s0.body_f.assign(np.array([[fx, 0.0, Fz, 0.0, 0.0, 0.0]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]; nc, fsum, _ = contacts_now(solver); rec.append((q[0] * 1e3, (z0 - q[2]) * 1e3, nc, fsum, fx))
    r = np.array(rec)
    if not np.isfinite(r).all() or abs(r[-1, 1]) > 30: return {"lost": True}
    s = r[150:]
    return {"lost": False, "depth_range_mm": float(s[:, 1].max() - s[:, 1].min()), "drive_std_N": float(s[:, 4].std()), "drive_peak_N": float(np.abs(s[:, 4]).max()),
            "fn_std_N": float(s[:, 3].std()), "contacts": [int(s[:, 2].min()), int(s[:, 2].max())], "x_trace": s[::6, 0].round(2).tolist(), "depth_trace": s[::6, 1].round(4).tolist(), "drive_trace": s[::6, 4].round(3).tolist()}

def twist(n, mode, x0, F=5.0, rate=0.05, dt=1 / 240, sub=4):
    """P0.2: a flat 10 mm block pressed at x0 (on a seam or a collider's middle) and twisted about the normal: the torque
    at which it has turned 2 deg, as an arm T / (mu N)."""
    model, pipe, solver, z0 = scene(n, "flat", mode, x0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts(); tr = []
    for i in range(600):
        Tz = 0.0 if i < 120 else rate * (i - 120) * dt
        for _ in range(sub):
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]; fl = -300.0 * (q[:2] - np.array([x0, 0.0])) - 3.0 * v[:2]
            s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], -min(F, F * (i + 1) / 60), 0.0, 0.0, Tz]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]
        if not np.isfinite(q).all(): return {"lost": True}
        tr.append((Tz, np.degrees(Rn.from_quat(q[3:]).as_euler("xyz")[2]), contacts_now(solver)[0]))
    tr = np.array(tr); mv = np.flatnonzero(np.abs(tr[:, 1]) > 2.0)
    Tb = float(tr[mv[0], 0]) if len(mv) else None
    return {"lost": False, "arm_mm": Tb / (1.3 * F) * 1e3 if Tb else None, "contacts": float(np.median(tr[100:120, 2]))}
