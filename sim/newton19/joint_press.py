"""Newton 1.9: an object pressed on the joint region of a straight finger section, three joint surfaces, point contact
vs hydroelastic contact (MuJoCo solver, Newton's contacts). Fixed geometry, z up = palmar, face of the pads at z = 0.

  void   pad [0, 39.8] | nothing | pad [61.5, 91], rigid floor 8 mm below the face under the gap
  rigid  pad [0, 39.8] | rigid housing [42, 59] 3.1 mm proud of the face | pad [61.5, 91]
  cont   pad [0, 39.8] | bridge pad | pad [61.5, 91]

Pads 19 mm wide, 4 mm thick, on a rigid backing plate. The object (30 g) starts over the joint (x = 50.6 mm) and is
pushed down by an external force. Reported: the deepest overlap of the object with rigid parts and with pads [mm]."""
import sys, json, numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
wp.config.quiet = True
MM = 1e-3; T, W = 4 * MM, 9.5 * MM

def box_sd(p, c, h):
    d = np.abs(p - c) - h; return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(1), 0)

def run(surface, obj, F, mode, kh_pad=1e9, kh_rigid=1e11, steps=480, dt=1 / 240, sub=4):
    hydro = mode != "point"
    if mode == "hydro10": kh_rigid = 1e10
    if mode == "hydro_sub16": sub = 16
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    def cfg(kind):
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, ke=6.9e3, kd=1.7e2, gap=0.001, margin=0.0, density=1.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = kh_pad if kind != "rigid" else kh_rigid; c.sdf_max_resolution = 64; c.sdf_narrow_band_range = (-0.006, 0.006)
        return c
    boxes = []  # (kind, centre, half)
    def add(kind, x0, x1, z0, z1, w=W):
        c, h = np.array([(x0 + x1) / 2, 0, (z0 + z1) / 2]), np.array([(x1 - x0) / 2, w, (z1 - z0) / 2])
        b.add_shape_box(-1, xform=wp.transform(tuple(c), wp.quat_identity()), hx=h[0], hy=h[1], hz=h[2], cfg=cfg(kind)); boxes.append((kind, c, h))
    add("pad", 0, 39.8 * MM, -T, 0); add("pad", 61.5 * MM, 91 * MM, -T, 0)
    add("rigid", 0, 39.8 * MM, -30 * MM, -T); add("rigid", 61.5 * MM, 91 * MM, -30 * MM, -T)  # backing
    if surface == "void": add("rigid", 39.8 * MM, 61.5 * MM, -30 * MM, -8 * MM)
    elif surface == "rigid": add("rigid", 42 * MM, 59 * MM, -30 * MM, 3.1 * MM)
    else: add("pad", 39.8 * MM, 61.5 * MM, -T, 0); add("rigid", 39.8 * MM, 61.5 * MM, -30 * MM, -T)
    kind, R = obj[:3], float(obj[3:]) * MM  # "bar5" (side 10 mm), "cyl5", "cyl10", "sph10"
    z0 = (3.1 * MM if surface == "rigid" else 0.0) + R + 0.0005
    body = b.add_body(xform=wp.transform((50.6 * MM, 0, z0), wp.quat_identity()))
    oc = cfg("obj"); L = 0.035
    if kind == "bar": b.add_shape_box(body, hx=R, hy=L, hz=R, cfg=oc)
    elif kind == "cyl": b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), np.pi / 2)), radius=R, half_height=L, cfg=oc)
    else: b.add_shape_sphere(body, radius=R, cfg=oc)
    m = 0.030; I = 0.4 * m * R * R
    b.body_mass[body] = m; b.body_inv_mass[body] = 1 / m; b.body_inertia[body] = wp.mat33(I, 0, 0, 0, I, 0, 0, 0, I); b.body_inv_inertia[body] = wp.mat33(1 / I, 0, 0, 0, 1 / I, 0, 0, 0, 1 / I)
    model = b.finalize()
    pipe = newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=1200, nconmax=600, iterations=20, ls_iterations=50, impratio=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); contacts = pipe.contacts()
    # surface samples of the object, body frame
    if kind == "bar":
        g = np.linspace(-1, 1, 21); P = np.array([[sx * R * a if ax == 0 else R * u, L * v, sx * R * a if ax == 2 else R * u] for ax in (0, 2) for sx in (-1, 1) for a in (1.0,) for u in g for v in g])
    else:
        th = np.linspace(0, 2 * np.pi, 180, endpoint=False); ys = np.linspace(-L, L, 21) if kind == "cyl" else [0.0]
        P = np.array([[R * np.cos(t), y, R * np.sin(t)] for t in th for y in ys])
        if kind == "sph":
            ph = np.linspace(-np.pi / 2, np.pi / 2, 61); P = np.array([[R * np.cos(p) * np.cos(t), R * np.cos(p) * np.sin(t), R * np.sin(p)] for t in th[::4] for p in ph])
    from scipy.spatial.transform import Rotation as Rn
    rig, pad, traj = [], [], []
    for i in range(steps):
        for _ in range(sub):
            s0.clear_forces(); s0.body_f.assign(np.array([[0.0, 0.0, -min(F, F * (i + 1) / 120.0), 0.0, 0.0, 0.0]], np.float32))
            pipe.collide(s0, contacts); solver.step(s0, s1, ctl, contacts, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]; Wp = Rn.from_quat(q[3:]).apply(P) + q[:3]
        def below(k_):  # how far the object's surface is below a box's top face, inside its footprint and above its bottom
            v = 0.0
            for k, c, h in boxes:
                if k != k_: continue
                m = (np.abs(Wp[:, 0] - c[0]) <= h[0]) & (np.abs(Wp[:, 1] - c[1]) <= h[1]) & (Wp[:, 2] >= c[2] - h[2])
                if m.any(): v = max(v, float((c[2] + h[2]) - Wp[m, 2].min()))
            return max(v, 0.0)
        r, p = below("rigid"), below("pad")
        rig.append(r * 1e3); pad.append(p * 1e3); traj.append(q[:3] * 1e3)
    rig, pad, traj = np.array(rig), np.array(pad), np.array(traj)
    fin = np.isfinite(traj).all()
    lost = "nan" if not fin else "through" if traj[:, 2].min() < -25 else "ejected" if traj[:, 2].max() > 60 else "away" if abs(traj[-1, 0] - 50.6) > 45 or abs(traj[-1, 1]) > 30 else ""
    ok = slice(0, int(np.argmax((np.abs(traj[:, 2]) > 25) | (np.abs(traj[:, 0] - 50.6) > 45))) or None) if lost else slice(None)
    rig, pad = rig[ok], pad[ok]
    return {"rigid_end": float(rig[-60:].mean()), "rigid_max": float(rig.max()), "pad_end": float(pad[-60:].mean()), "pad_max": float(pad.max()), "x_end": float(traj[-1, 0]), "z_end": float(traj[-1, 2]), "z_std": float(traj[-60:, 2].std()) if fin else float("nan"), "lost": lost}

if __name__ == "__main__":
    out = {}
    MODES = ("point", "hydro", "hydro10", "hydro_sub16")
    print("surface object  F[N] | " + " | ".join(f"{m:>24s}" for m in MODES) + "    (rigid overlap end/max ; pad overlap end/max [mm])")
    for obj in ("bar5", "cyl5", "sph10"):
        for surface in ("void", "rigid", "cont"):
            for F in (5.0, 20.0):
                row = f"{surface:6s} {obj:6s} {F:5.0f} |"
                for mode in MODES:
                    try:
                        r = run(surface, obj, F, mode); out[f"{surface}_{obj}_{F:g}_{mode}"] = r
                        row += f" {r['rigid_end']:4.2f}/{r['rigid_max']:5.2f} ; {r['pad_end']:4.2f}/{r['pad_max']:5.2f} {r['lost'] or '':7s}|"
                    except Exception as e: row += f" failed {str(e)[:40]} |"
                print(row, flush=True)
    json.dump(out, open(sys.argv[1] if len(sys.argv) > 1 else "joint_press.json", "w"), indent=1)
