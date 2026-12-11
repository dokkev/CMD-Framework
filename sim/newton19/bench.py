"""Stay in Touch Track E: isolated computational cost of the contact representations of Tracks A-C.

One scene per condition: a sphere R10 pressed at 10 N onto a 40 x 19 x 4 mm pad on a rigid backing, replicated into
W independent worlds. Pad variants: one box, eight boxes (Track C split), the half-ellipse hull (set B's section,
Track A), a spherical-cap texture h 0.5 mm, p 4 mm (Track B). Contact: point (training stiffness) or hydroelastic
(pad 1e9, object and backing 1e11 Pa/m). Solver settings as in the Track A-C scenes (MuJoCo-Warp Newton solver,
20 iterations, dt 1/960 s per substep), no CUDA graph. Contact buffers per world: 64 contacts and 512 constraint
rows for point contact, 512 and 3072 for hydroelastic (the textured pad needs 242 hydroelastic contacts at 10 N).

Each condition runs in its own process (``bench.py out.json`` spawns ``bench.py --one cond W``): the build and the
first steps (kernel compilation) are timed apart; then 100 warm-up substeps, a device synchronize, and 300 timed
substeps with a synchronize at the end. Memory is the Warp mempool high-water mark. Run with Newton 1.9."""
import json, os, subprocess, sys, time
import numpy as np

MM = 1e-3; L, W_, T = 40 * MM, 19 * MM, 4 * MM
CONDS = ["box_point", "split8_point", "hull_point", "texture_point", "box_hydro", "split8_hydro", "hull_hydro", "texture_hydro"]
WORLDS = [1, 16, 128, 1024, 4096]


def one(cond, nworld):
    import warp as wp, newton
    from newton.geometry import HydroelasticSDF
    wp.config.quiet = True
    pad, mode = cond.split("_"); hydro = mode == "hydro"
    t0 = time.perf_counter()
    b = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))

    def cfg(kind, mesh=False):
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, ke=6.9e3, kd=2 * np.sqrt(6.9e3 * 0.03), gap=0.001, margin=0.0, density=1.0)
        if hydro:
            c.is_hydroelastic = True; c.kh = 1e9 if kind == "pad" else 1e11
            if not mesh: c.sdf_max_resolution = 64; c.sdf_narrow_band_range = (-0.006, 0.006)
        return c
    nshape = 0
    if pad in ("box", "split8"):
        n = 1 if pad == "box" else 8
        for i in range(n):
            xa, xb = -L / 2 + i * L / n, -L / 2 + (i + 1) * L / n
            b.add_shape_box(-1, xform=wp.transform(((xa + xb) / 2, 0, -T / 2), wp.quat_identity()), hx=(xb - xa) / 2, hy=W_ / 2, hz=T / 2, cfg=cfg("pad")); nshape += 1
    elif pad == "hull":
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import curvature as cv
        m = cv.pad_mesh(cv.ci.PadProfile("h", ellipse_mm=4.0, across_width=True))
        if hydro: m.build_sdf(max_resolution=64, narrow_band_range=(-0.006, 0.006), margin=0.005)
        b.add_shape_convex_hull(-1, mesh=m, cfg=cfg("pad", mesh=True)); nshape += 1
    else:
        h, p = 0.5 * MM, 4 * MM; a = 0.4 * p; r = (a * a + h * h) / (2 * h)
        b.add_shape_box(-1, xform=wp.transform((0, 0, -h - (T - h) / 2), wp.quat_identity()), hx=L / 2, hy=W_ / 2, hz=(T - h) / 2, cfg=cfg("pad")); nshape += 1
        for x in np.arange(-np.floor(L / 2 / p) * p, L / 2 + 1e-9, p):
            for y in np.arange(-np.floor(W_ / 2 / p) * p, W_ / 2 + 1e-9, p):
                b.add_shape_sphere(-1, xform=wp.transform((x, y, -r), wp.quat_identity()), radius=r, cfg=cfg("pad")); nshape += 1
    b.add_shape_box(-1, xform=wp.transform((0, 0, -T - 5 * MM), wp.quat_identity()), hx=0.03, hy=0.02, hz=5 * MM, cfg=cfg("rigid")); nshape += 1
    R = 10 * MM; body = b.add_body(xform=wp.transform((0.0, 0.0, R + 0.0003), wp.quat_identity()))
    b.add_shape_sphere(body, radius=R, cfg=cfg("obj"))
    m_ = 0.030; I = 0.4 * m_ * R * R
    b.body_mass[body] = m_; b.body_inv_mass[body] = 1 / m_; b.body_inertia[body] = wp.mat33(I, 0, 0, 0, I, 0, 0, 0, I); b.body_inv_inertia[body] = wp.mat33(1 / I, 0, 0, 0, 1 / I, 0, 0, 0, 1 / I)
    if os.environ.get("BENCH_NOREP") and nworld == 1: model = b.finalize()
    else:
        scene = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81)); scene.replicate(b, nworld)
        model = scene.finalize()
    bf = float(os.environ.get("BENCH_BUFFER_FRACTION", 1.0))
    pipe = newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config(buffer_fraction=bf)) if hydro else {}))
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic", njmax=3072 if hydro else 512, nconmax=512 if hydro else 64, iterations=20, ls_iterations=50, impratio=10.0)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    dt = 1 / 960

    @wp.kernel
    def load(q: wp.array(dtype=wp.transform), qd: wp.array(dtype=wp.spatial_vector), fz: float, out: wp.array(dtype=wp.spatial_vector)):
        i = wp.tid(); p = wp.transform_get_translation(q[i]); v = qd[i]  # lateral guide as in the Track A-C scenes
        out[i] = wp.spatial_vector(-300.0 * p[0] - 3.0 * v[0], -300.0 * p[1] - 3.0 * v[1], fz, 0.0, 0.0, 0.0)
    it = [0]

    def step(k):  # the force ramps over the first 60 substeps, as in the Track A-C scenes
        nonlocal s0, s1
        for _ in range(k):
            s0.clear_forces(); fz = -10.0 * min(1.0, (it[0] + 1) / 60); it[0] += 1
            wp.launch(load, dim=model.body_count, inputs=[s0.body_q, s0.body_qd, fz], outputs=[s0.body_f])
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, dt); s0, s1 = s1, s0
    build_s = time.perf_counter() - t0
    t1 = time.perf_counter(); step(5); wp.synchronize(); first_s = time.perf_counter() - t1
    step(95); wp.synchronize()
    graph = os.environ.get("BENCH_GRAPH") == "1"
    if graph:  # two substeps per graph, so the state buffers swap back to the captured assignment
        with wp.ScopedCapture() as cap: step(2)
        wp.capture_launch(cap.graph); wp.synchronize()
        t2 = time.perf_counter()
        for _ in range(150): wp.capture_launch(cap.graph)
        wp.synchronize(); run_s = time.perf_counter() - t2
    else:
        t2 = time.perf_counter(); step(300); wp.synchronize(); run_s = time.perf_counter() - t2
    q = s0.body_q.numpy(); z = q[:, 2]
    nacon = int(solver.mjw_data.nacon.numpy()[0])
    return {"cond": cond, "worlds": nworld, "pad_shapes": nshape, "build_s": build_s, "first5_s": first_s,
            "ms_per_substep": run_s / 300 * 1e3, "world_substeps_per_s": nworld * 300 / run_s,
            "mem_high_MB": wp.get_mempool_used_mem_high("cuda:0") / 2**20, "contacts_per_world": nacon / nworld,
            "depth_mm_median": float((R - np.median(z)) * 1e3), "finite": bool(np.isfinite(q).all()), "graph": graph, "buffer_fraction": bf}


if __name__ == "__main__":
    if sys.argv[1] == "--one":
        print(json.dumps(one(sys.argv[2], int(sys.argv[3])))); sys.exit(0)
    out = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
    conds = sys.argv[2].split(",") if len(sys.argv) > 2 else CONDS
    if len(sys.argv) > 3: WORLDS = [int(w) for w in sys.argv[3].split(",")]
    for c in conds:
        for w in WORLDS:
            k = f"{c}_W{w}" + ("_graph" if os.environ.get("BENCH_GRAPH") == "1" else "") + (f"_bf{os.environ['BENCH_BUFFER_FRACTION']}" if os.environ.get("BENCH_BUFFER_FRACTION") else "")
            if k in out: continue
            p = subprocess.run([sys.executable, __file__, "--one", c, str(w)], capture_output=True, text=True, timeout=1800)
            line = [s for s in p.stdout.splitlines() if s.startswith("{")]
            out[k] = json.loads(line[-1]) if line else {"cond": c, "worlds": w, "error": (p.stderr or "")[-600:]}
            r = out[k]
            print(k, "ERROR " + r["error"][-200:].replace("\n", " ") if "error" in r else
                  f"{r['ms_per_substep']:.2f} ms/substep  {r['world_substeps_per_s']:.0f} world-substeps/s  mem {r['mem_high_MB']:.0f} MB  "
                  f"contacts/world {r['contacts_per_world']:.1f}  depth {r['depth_mm_median']:.2f}  build {r['build_s']:.1f}s first5 {r['first5_s']:.1f}s", flush=True)
            json.dump(out, open(sys.argv[1], "w"), indent=1)
            if "error" in r: break
