"""Stay in Touch Phase II P0.3-P0.5: the continuous-pad walk policy's through-pad states reduced to one contact.

Mining (``sim/isaaclab/scripts/stay_in_touch/failure_states.py``): 9,897 of 18,447 steps of the seed-20 policy press
the cylinder (R 15 mm, 70 mm long) past a pad's 4 mm thickness; the deepest point is on an outer finger's proximal pad,
mid-length, about 2 mm from the pad's lateral edge, with the cylinder tilted 24 deg (median; 11 deg otherwise).
The minimal scene: one pad on a rigid backing and the cylinder held at a tilt (orientation PD, as by the other
fingers), pressed by an external force so that its lowest rim lands at a chosen distance from the pad's lateral edge.

Variables: pad profile (flat box; the walk hands' two-way 1 mm dome; set B's half-ellipse; the rounded flat), tilt,
edge distance, force; point contact (training stiffness) and hydroelastic (pad 1e9, object and backing 1e11 Pa/m).
Measured: the deepest overlap with the pad and with the backing (analytic, from the object's pose), the pad's
local thickness under that point. Run with Newton 1.9."""
import json, sys
import numpy as np, warp as wp, newton
from newton.geometry import HydroelasticSDF
from scipy.spatial.transform import Rotation as Rn
sys.path.insert(0, "/home/dk/workspace/cmd_framework/sim/newton19")
import curvature as cv
wp.config.quiet = True
MM = 1e-3; R, HL = 15 * MM, 35 * MM; HW = cv.HALF[2]

def rim_points(tilt):
    th = np.linspace(0, 2 * np.pi, 360, endpoint=False); ys = np.linspace(-HL, HL, 41)
    side = np.array([[R * np.cos(t), y, R * np.sin(t)] for t in th[::6] for y in ys])
    caps = np.array([[r * np.cos(t), s * HL, r * np.sin(t)] for s in (-1, 1) for r in np.linspace(0, R, 8) for t in th[::4]])
    P = np.vstack([side, caps]); return Rn.from_euler("x", tilt, degrees=True).apply(P)

def run(profile, tilt, edge_mm, F, mode, steps=300, dt=1 / 240, sub=16):
    hydro = mode == "hydro"; b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    def cfg(kind, mesh=False):
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, ke=cv.KE0, kd=2 * np.sqrt(cv.KE0 * 0.03), gap=0.001, margin=0.0, density=1.0, mu_torsional=0.0, mu_rolling=0.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = 1e9 if kind == "pad" else 1e11
            if not mesh: c.sdf_max_resolution = cv.HYDRO_RES; c.sdf_narrow_band_range = (-cv.HYDRO_BAND, cv.HYDRO_BAND)
        return c
    T = (profile[1] if isinstance(profile, tuple) else 4.0) * MM  # pad thickness (a tuple: a flat box this thick)
    if profile is None or isinstance(profile, tuple): b.add_shape_box(-1, xform=wp.transform((0, 0, -T / 2), wp.quat_identity()), hx=cv.HALF[0], hy=HW, hz=T / 2, cfg=cfg("pad"))
    else:
        m = cv.pad_mesh(profile)
        if hydro: m.build_sdf(max_resolution=cv.HYDRO_RES, narrow_band_range=(-cv.HYDRO_BAND, cv.HYDRO_BAND), margin=0.005)
        b.add_shape_convex_hull(-1, mesh=m, cfg=cfg("pad", mesh=True))
    b.add_shape_box(-1, xform=wp.transform((0, 0, -T - 5 * MM), wp.quat_identity()), hx=cv.HALF[0], hy=HW, hz=5 * MM, cfg=cfg("rigid"))  # the link behind the pad, as wide as the pad
    P = rim_points(tilt); low = P[np.argmin(P[:, 2])]
    yc = (HW - edge_mm * MM) - low[1]; zc = -low[2] + 0.0005
    q0 = Rn.from_euler("x", tilt, degrees=True).as_quat()
    body = b.add_body(xform=wp.transform((0.0, yc, zc), wp.quat(*q0)))
    b.add_shape_cylinder(body, xform=wp.transform((0, 0, 0), wp.quat_from_axis_angle(wp.vec3(1, 0, 0), float(np.pi / 2))), radius=R, half_height=HL, cfg=cfg("obj"))
    m_ = 0.030; Ixx = m_ * (3 * R * R + 4 * HL * HL) / 12; Iyy = m_ * R * R / 2
    b.body_mass[body] = m_; b.body_inv_mass[body] = 1 / m_
    b.body_inertia[body] = wp.mat33(Ixx, 0, 0, 0, Iyy, 0, 0, 0, Ixx); b.body_inv_inertia[body] = wp.mat33(1 / Ixx, 0, 0, 0, 1 / Iyy, 0, 0, 0, 1 / Ixx)
    model = b.finalize()
    pipe = newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=cv.hydro_config()) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=3000, nconmax=1000, iterations=20, ls_iterations=50, impratio=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    k_r = 5.0; c_r = 2 * np.sqrt(k_r * Ixx); Rq0 = Rn.from_quat(q0); Pl = rim_points(0.0)  # firmly held (16 substeps keep the explicit PD stable)
    hist = []
    for i in range(steps):
        Fz = -min(F, F * (i + 1) / 60.0)
        for _ in range(sub):
            q = s0.body_q.numpy()[0]; v = s0.body_qd.numpy()[0]
            err = (Rq0 * Rn.from_quat(q[3:]).inv()).as_rotvec(); a = Rn.from_quat(q[3:]).apply([0, 1, 0])
            w = np.asarray(v[3:6]); err -= a * (err @ a); w = w - a * (w @ a)  # no spin about the cylinder's own axis
            tq = k_r * err - c_r * w  # held at the tilt, as by the other fingers
            fl = -300.0 * (q[:2] - np.array([0.0, yc])) - 3.0 * v[:2]
            s0.clear_forces(); s0.body_f.assign(np.array([[fl[0], fl[1], Fz, *tq]], np.float32))
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt / sub); s0, s1 = s1, s0
        q = s0.body_q.numpy()[0]
        if not np.isfinite(q).all(): return {"lost": True}
        W = Rn.from_quat(q[3:]).apply(Pl) + q[:3]
        if i >= steps - 30: hist.append(W)
    W = np.concatenate(hist)
    inside_pad = (np.abs(W[:, 0]) <= cv.HALF[0]) & (np.abs(W[:, 1]) <= HW)
    top = np.zeros(len(W))
    if profile is not None and not isinstance(profile, tuple):
        y = np.abs(W[:, 1])
        if profile.ellipse_mm: top = np.minimum(4 * MM, profile.ellipse_mm * MM * np.sqrt(np.clip(1 - (y / HW) ** 2, 0, 1))) - 4 * MM
        elif profile.dome or profile.across_width:
            cw = profile.crown_wid_mm if profile.dome else profile.crown_mm
            top = cv.ci.contact_face_height(np.clip(y, 0, HW), HW, cv.HALF[1], cw * MM) - cv.HALF[1]
            if profile.dome: top = top + (cv.ci.contact_face_height(np.clip(np.abs(W[:, 0]), 0, cv.HALF[0]), cv.HALF[0], cv.HALF[1], profile.crown_mm * MM) - cv.HALF[1])
    pad_ov = np.where(inside_pad, top - W[:, 2], 0.0); back_ov = np.where(inside_pad & (W[:, 2] > -T - 10 * MM), -T - W[:, 2], 0.0)
    k = int(np.argmax(pad_ov)); loc_th = (top[k] + T)
    return {"lost": False, "pad_overlap_mm": float(max(pad_ov.max(), 0) * 1e3), "local_thickness_mm": float(loc_th * 1e3), "ratio": float(max(pad_ov.max(), 0) / max(loc_th, 1e-4)),
            "backing_overlap_mm": float(max(back_ov.max(), 0) * 1e3), "deepest_y_mm": float(W[k, 1] * 1e3), "tilt_end_deg": float(np.degrees(np.arccos(abs(Rn.from_quat(q[3:]).apply([0, 1, 0])[1])))),
            "contacts": int(solver.mjw_data.nacon.numpy()[0])}

PROFILES = {"flat (box)": None, "two-way dome 1x1 (walk hands)": cv.ci.PadProfile("d", crown_mm=1.0, crown_wid_mm=1.0, dome_grid=(11, 5)),
            "half-ellipse (set B)": cv.ci.PadProfile("h", ellipse_mm=4.0, across_width=True), "rounded flat (ellipse 6)": cv.ci.PadProfile("r", ellipse_mm=6.0, across_width=True), "flat (box) 6 mm": ("box", 6.0), "flat (box) 8 mm": ("box", 8.0)}
if __name__ == "__main__":
    out = {}
    for pname, prof in PROFILES.items():
        for mode in ("point", "hydro"):
            for tilt in (0.0, 24.0):
                for edge in (2.0, 9.5):
                    for F in (5.0, 20.0):
                        k = f"{pname}|{mode}|tilt{tilt:g}|edge{edge:g}|F{F:g}"; out[k] = r = run(prof, tilt, edge, F, mode)
                        print(k, "LOST" if r["lost"] else f"pad {r['pad_overlap_mm']:.2f} mm of {r['local_thickness_mm']:.2f} (x{r['ratio']:.2f}) backing {r['backing_overlap_mm']:.2f} at y {r['deepest_y_mm']:.1f} tilt {r['tilt_end_deg']:.0f} contacts {r['contacts']}", flush=True)
            json.dump(out, open(sys.argv[1], "w"), indent=1)
