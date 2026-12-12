"""SiT Study 2 Experiment G: tuned Newton hydroelastic — the block tilt wrench (fidelity, against the FEA reference) and
its cost, over a limited sweep of the settings Newton 1.9 exposes (GPU, MuJoCo-Warp solver).

Scene per world: one pad from the SSoT (``scenes.newton_pad.add_pad_shapes``, hydroelastic, pressure-per-depth kh) on
the world body, and the 16 x 16 x 8 mm block (hydroelastic, kh 1e11) on a prismatic z joint whose frame holds the
commanded tilt (x, y and orientation held: the z_only fixture), loaded by its weight (mass = F / g). Settings swept:
the pad's SDF ``max_resolution`` and narrow band, contact reduction on/off, substeps per 1/240 s step, and kh
(calibrated: one value per pad matching the FEA R10 / 5 N indentation, ``--kh``).

Wrench: Newton's CONTACT_F observable (one spatial force per contact row) with the contact points, summed about o =
(0, 0, 0) with ``core.contact_mechanics.wrench`` (vertical-force-weighted CoP, moment about the tilt axis), mean of the
last 30 of 150 steps of world 0; every world runs the same tilt list (world w gets tilt w mod len(tilts)) so one
build covers the sweep. Cost: world-steps/s from a CUDA graph of one step (after warm-up) and Warp's mempool peak.

    uv run python study2/expG_newton_hydro.py out.json --pad=F --res=64 --band=6 --reduce=1 --sub=4 --kh=1e9 --worlds=256
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3
HALF = (8 * MM, 8 * MM, 4 * MM)
TILTS = [("x", t) for t in (0.0, 0.5, 1.0, 2.0, 4.0, -1.0, -4.0)] + [("y", t) for t in (0.5, 1.0, 2.0, 4.0, -1.0, -4.0)]


def arg(name, default):
    return next((a.split("=", 1)[1] for a in sys.argv if a.startswith(f"--{name}=")), default)


def low_z(axis, th):
    from scipy.spatial.transform import Rotation
    c = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * np.array(HALF)
    return -(c @ Rotation.from_euler(axis, th, degrees=True).as_matrix().T)[:, 2].min()


ITERS = 20
HCFG = {}  # extra HydroelasticSDF.Config fields (moment_matching, anchor_contact, buffer_fraction, ...)
TAU_DAMP = 0.02  # s: hydroelastic damping = stiffness x tau (pad kd/ke; object 0): near-critical for the 0.5 kg load at ~5 kN/m


def build(pad_name, worlds, res, band, reduce, kh, F, obj="block", tau=None):
    import newton
    import warp as wp
    from newton.geometry import HydroelasticSDF
    from scipy.spatial.transform import Rotation

    from core.contact_surface import pad
    from scenes.newton_pad import add_pad_shapes

    def cfg(kind, mesh=False):
        t_ = TAU_DAMP if tau is None else tau
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, margin=0.0, gap=0.001, density=1.0,
                                            ke=1.0, kd=t_ if kind == "pad" else 0.0)
        c.is_hydroelastic = True; c.kh = kh if kind == "pad" else 1e11
        if not mesh:
            c.sdf_max_resolution = res if kind == "pad" else 64
            c.sdf_narrow_band_range = (-band, band) if kind == "pad" else (-0.006, 0.006)
        return c

    main = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    for w in range(worlds):
        ax, th = TILTS[w % len(TILTS)]
        one = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
        if obj == "sphere":
            ax, th = "x", 0.0
        Rm = Rotation.from_euler(ax, th, degrees=True); q = Rm.as_quat()  # x y z w
        z0 = (low_z(ax, th) if obj != "sphere" else 0.010) + 0.0002
        body = one.add_link(xform=wp.transform((0.0, 0.0, z0), wp.quat(*q)))  # no automatic free joint
        if obj == "sphere":  # R10 calibration object (S2-20 / F5 condition), on the same z-only joint
            one.add_shape_sphere(body, radius=0.010, cfg=cfg("obj"))
        else:
            one.add_shape_box(body, hx=HALF[0], hy=HALF[1], hz=HALF[2], cfg=cfg("obj"))
        m = F / 9.81
        one.body_mass[body] = m; one.body_inv_mass[body] = 1 / m
        # joint frame = the tilted body frame at z0; its axis R^T e_z is the world vertical: translation along world z only
        j = one.add_joint_prismatic(-1, body, parent_xform=wp.transform((0.0, 0.0, z0), wp.quat(*q)), child_xform=wp.transform_identity(),
                                    axis=tuple(float(v) for v in Rm.inv().apply([0.0, 0.0, 1.0])))
        one.add_articulation([j])
        spec = pad(pad_name)
        add_pad_shapes(one, spec, cfg, True, body=-1, sdf=dict(max_resolution=res, narrow_band_range=(-band, band), margin=0.005))
        main.add_world(one) if hasattr(main, "add_world") else main.add_builder(one)
    model = main.finalize()
    pipe = newton.CollisionPipeline(model, sdf_hydroelastic_config=HydroelasticSDF.Config(reduce_contacts=reduce, generate_damping=True, **HCFG))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic",
                                         iterations=ITERS, ls_iterations=50, impratio=10.0, njmax=600, nconmax=300)
    return model, pipe, solver


def run(pad_name, worlds, res, band, reduce, sub, kh, F=5.0, steps=150):
    import newton
    import warp as wp
    from core.contact_mechanics import wrench as wr
    t0 = time.time()
    model, pipe, solver = build(pad_name, worlds, res, band, reduce, kh, F)
    con = pipe.contacts()
    obs = solver.observables(contacts=con, kinds={solver.ObservableKind.CONTACT_F})
    s0, s1, ctl = model.state(), model.state(), model.control()
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0)
    h = 1 / 240 / sub
    build_s = time.time() - t0

    def step(last_obs=False):
        nonlocal s0, s1
        for k in range(sub):
            pipe.collide(s0, con)
            solver.step(s0, s1, ctl, con, h, observables=obs if (last_obs and k == sub - 1) else None); s0, s1 = s1, s0

    n_t = min(worlds, len(TILTS)); acc = {i: [] for i in range(n_t)}
    for k in range(steps):
        step(last_obs=k >= steps - 30)
        if k >= steps - 30:
            n = int(con.rigid_contact_count.numpy()[0]); f6 = obs.contact_f.numpy()[:n]
            s0_ = con.rigid_contact_shape0.numpy()[:n]; s1_ = con.rigid_contact_shape1.numpy()[:n]
            p0 = con.rigid_contact_point0.numpy()[:n]; p1 = con.rigid_contact_point1.numpy()[:n]
            bq = s0.body_q.numpy(); sb = model.shape_body.numpy(); sw = model.shape_world.numpy()  # one body per world: body i = world i
            w0 = sw[s0_]; w1 = sw[s1_]; wc = np.where(w0 >= 0, w0, w1)
            b0 = sb[s0_]; pts = p0.copy()
            mov = b0 >= 0
            if mov.any():  # shape0 on the block: body-frame point to world
                from scipy.spatial.transform import Rotation
                q = bq[b0[mov]]; pts[mov] = q[:, :3] + Rotation.from_quat(q[:, 3:]).apply(p0[mov])
            for i in range(n_t):
                m = wc == i
                if not m.any():
                    continue
                P, Fs = pts[m], f6[m, :3]
                Fw, Mo = wr.total_wrench(P, Fs, None, (0, 0, 0))
                if Fw[2] < 0:
                    Fs = -Fs; Fw, Mo = -Fw, -Mo
                acc[i].append([*Fw, *Mo, *wr.cop_vertical(P, Fs), float(bq[i][2]), int(m.sum())])
    out = {}
    for i in range(n_t):
        ax, th = TILTS[i]
        if not acc[i]:
            out[f"{ax}|{th}"] = {"valid": False}; continue
        a = np.nanmean(np.array(acc[i]), 0)
        out[f"{ax}|{th}"] = {"valid": True, "F_N": a[0:3].tolist(), "M_o_Nmm": (a[3:6] / MM).tolist(), "cop_vertical_mm": (a[6:8] / MM).tolist(),
                             "indentation_mm": float((low_z(ax, th) - a[8]) / MM), "contacts": float(a[9])}
    wp.synchronize()
    with wp.ScopedCapture() as cap:
        step()
    for _ in range(5):
        wp.capture_launch(cap.graph)
    wp.synchronize(); t = time.perf_counter()
    for _ in range(40):
        wp.capture_launch(cap.graph)
    wp.synchronize(); wall = time.perf_counter() - t
    mem = wp.get_mempool_used_mem_high(wp.get_device()) / 2**20
    return {"pad": pad_name, "worlds": worlds, "sdf_res": res, "band_mm": band / MM, "reduce": reduce, "substeps": sub, "kh_Pa_per_m": kh, "F_N": F,
            "build_s": build_s, "world_steps_per_s": worlds * 40 / wall, "sim_s_per_wall_s": worlds * 40 / 240 / wall, "mempool_high_MiB": mem,
            "contacts_per_world": int(con.rigid_contact_count.numpy()[0]) / worlds, "tilts": out}


def main():
    path = Path(sys.argv[1])
    for name, key in (("moment", "moment_matching"), ("anchor", "anchor_contact")):
        if arg(name, "0") == "1":
            HCFG[key] = True
    if arg("buffer", ""):
        HCFG["buffer_fraction"] = float(arg("buffer", "1"))
    r = run(arg("pad", "F"), int(arg("worlds", "13")), int(arg("res", "64")), float(arg("band", "6")) * MM, arg("reduce", "1") == "1",
            int(arg("sub", "4")), float(arg("kh", "1e9")))
    key = f"newton_hydro|{r['pad']}|res{r['sdf_res']}|band{r['band_mm']:g}|red{int(r['reduce'])}|sub{r['substeps']}|kh{r['kh_Pa_per_m']:.3g}|n{r['worlds']}" + "".join(f"|{k}{v}" for k, v in sorted(HCFG.items()))
    r["hydro_config"] = dict(HCFG)
    import newton
    out = json.loads(path.read_text()) if path.exists() else {}
    out["_meta"] = {"script": "sim/study2/expG_newton_hydro.py", "newton": newton.__version__}
    out[key] = r; path.write_text(json.dumps(out, indent=1, default=float))
    print(key, f"{r['world_steps_per_s']:.0f} w-steps/s mem {r['mempool_high_MiB']:.0f} MiB contacts/world {r['contacts_per_world']:.1f}")
    for k, v in r["tilts"].items():
        if v["valid"]:
            print("  ", k, "Fz", round(v["F_N"][2], 3), "cop", [round(c, 2) for c in v["cop_vertical_mm"]], "M", [round(c, 2) for c in v["M_o_Nmm"][:2]], "ind", round(v["indentation_mm"], 3))


if __name__ == "__main__":
    main()


def sphere_depth(pad_name, kh, res=64, band=6 * MM, reduce=True, sub=4, F=5.0, steps=200):
    """Indentation [mm] of the R10 sphere at F (one world): the F5 calibration condition."""
    import newton
    model, pipe, solver = build(pad_name, 1, res, band, reduce, kh, F, obj="sphere")
    con = pipe.contacts(); s0, s1, ctl = model.state(), model.state(), model.control()
    newton.eval_fk(model, model.joint_q, model.joint_qd, s0); zs = []
    for k in range(steps):
        for _ in range(sub):
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, 1 / 240 / sub); s0, s1 = s1, s0
        if k >= steps - 30:
            zs.append(float(s0.body_q.numpy()[0][2]))
    z = np.mean(zs)
    return float((0.010 - z) / MM) if np.isfinite(z) else None


def calibrate(pad_name, target_mm, **kw):
    """kh [Pa/m] matching the FEA sphere indentation: bisection in log kh (depth falls with kh)."""
    lo, hi = 1e6, 1e11
    for _ in range(14):
        mid = np.sqrt(lo * hi); d = sphere_depth(pad_name, mid, **kw)
        if d is None or d > target_mm:
            lo = mid
        else:
            hi = mid
    kh = np.sqrt(lo * hi)
    return kh, sphere_depth(pad_name, kh, **kw)
