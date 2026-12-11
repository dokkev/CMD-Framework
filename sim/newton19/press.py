"""Static press on a pad in Newton 1.9: hydroelastic (SDF) vs point contact, MuJoCo solver, Newton's contacts.
A fixed pad (box 40 x 19 x t mm) and a free indenter resting on it under its weight F = m g."""
import sys, numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
wp.config.quiet = True

def run(indenter, F, hydro, kh=1.0e9, t=0.004, steps=600, dt=1 / 240, sub=4, pad="box"):
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    cfg = newton.ModelBuilder.ShapeConfig(mu=1.0, ke=6.9e3, kd=1.7e2, gap=0.001, margin=0.0, is_hydroelastic=hydro, kh=kh)
    if hydro:
        cfg.sdf_max_resolution = 64; cfg.sdf_narrow_band_range = (-0.006, 0.006)
    b.add_shape_box(-1, xform=wp.transform((0, 0, t / 2), wp.quat_identity()), hx=0.020, hy=0.0095, hz=t / 2, cfg=cfg)
    m = 0.030  # the tasks' object; the load is an external force, as a finger's
    R = 0.015
    body = b.add_body(xform=wp.transform((0, 0, t + R + 0.0005), wp.quat_identity()))
    c2 = newton.ModelBuilder.ShapeConfig(mu=1.0, ke=6.9e3, kd=1.7e2, gap=0.001, margin=0.0, is_hydroelastic=hydro, kh=kh, density=1.0)
    if hydro:
        c2.sdf_max_resolution = 64; c2.sdf_narrow_band_range = (-0.006, 0.006)
    if indenter == "sphere": b.add_shape_sphere(body, radius=R, cfg=c2)
    elif indenter == "cylinder": b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=0.035, cfg=c2)
    else: b.add_shape_box(body, hx=R, hy=0.035, hz=R, cfg=c2)
    b.body_mass[body] = m; b.body_inv_mass[body] = 1.0 / m
    I = 0.4 * m * R * R; b.body_inertia[body] = wp.mat33(I, 0, 0, 0, I, 0, 0, 0, I); b.body_inv_inertia[body] = wp.mat33(1 / I, 0, 0, 0, 1 / I, 0, 0, 0, 1 / I)
    model = b.finalize()
    kw = dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}
    pipe = newton.CollisionPipeline(model, **kw)
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=400, nconmax=400, iterations=20, ls_iterations=50, impratio=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); contacts = pipe.contacts()
    zs = []
    for i in range(steps):
        for _ in range(sub):
            s0.clear_forces(); s0.body_f.assign(np.array([[0.0, 0.0, -min(F, F * (i + 1) / 120.0), 0.0, 0.0, 0.0]], np.float32)); pipe.collide(s0, contacts); solver.step(s0, s1, ctl, contacts, dt / sub); s0, s1 = s1, s0
        zs.append(float(s0.body_q.numpy()[0][2]))
    z = np.array(zs); pen = (t + R - z[-100:].mean()) * 1e3
    n = int(contacts.rigid_contact_count.numpy()[0]) if hasattr(contacts, "rigid_contact_count") else -1
    return pen, (z[-100:].std()) * 1e3, n

if __name__ == "__main__":
    print(f"{'indenter':9s} {'F [N]':>6s} | point | hydro kh=1e9 | hydro kh=1e10   (depth mm (std) contacts)")
    for ind in ("sphere", "cylinder", "box"):
        for F in (1.0, 5.0, 20.0, 50.0):
            row = f"{ind:9s} {F:6.1f} |"
            for hydro, kh in ((False, 0), (True, 1e9), (True, 1e10)):
                try: p, s, n = run(ind, F, hydro, kh=kh or 1e9); row += f"  {p:7.3f} ({s:.3f}) {n:4d}   |"
                except Exception as e: row += f"  failed: {str(e)[:70]} |"
            print(row, flush=True)
