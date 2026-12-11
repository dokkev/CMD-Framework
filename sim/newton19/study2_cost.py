"""SiT Study 2, E2.9: computational cost of each pad in the training setting.

The held-sphere press scene (5 N, lateral guide) of each pad, replicated into W worlds. Point contact: MuJoCo-Warp
collision with the training contact model (``SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train``), one 1/240 s step per
step; hydroelastic: Newton HydroelasticSDF, 4 substeps. Each condition runs in its own process: build, 100 warm-up
steps, then 300 steps replayed as a CUDA graph between device synchronizations. Recorded: ms per physics step,
world-steps/s, Warp mempool high-water mark, reported and active contacts per world, buffer use (reported contacts /
nconmax). Run alone on the GPU (Newton 1.9):

    SIT_COLLISION=mujoco SIT_CONTACT_MODEL=train python study2_cost.py out.json"""
import json, os, subprocess, sys, time
import numpy as np

PADS = {"C": "half-ellipse (ellipse 4)", "F": "rounded flat (ellipse 6)", "W": "sine-wave (V1W)", "flat": "flat (box)", "bump": "bump"}
WORLDS = {"point": [1, 128, 1024, 4096], "hydro": [1, 128]}
BUF = {"point": dict(nconmax=96, njmax=768), "hydro": dict(nconmax=512, njmax=3072)}


def one(pad, mode, nworld, obj="sphere"):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import warp as wp, newton
    from newton.geometry import HydroelasticSDF
    import curvature as cv
    wp.config.quiet = True
    t0 = time.perf_counter()
    ke = cv.TRAIN_KE if (cv.CONTACT_MODEL == "train" and mode == "point") else cv.KE0
    b, opts, R, back = cv.scene(cv.PROFILES[PADS[pad]], obj, mode, ke, 0.0, 0.0, inertia=10.0, build_only=True)
    scene = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    if cv.CONTACT_MODEL == "train" and mode == "point": newton.solvers.SolverMuJoCo.register_custom_attributes(scene)
    scene.replicate(b, nworld)
    model = scene.finalize()
    hydro = mode == "hydro"; mj = opts["use_mujoco_contacts"]
    pipe = cv.MujocoContacts() if mj else newton.CollisionPipeline(model, **(dict(sdf_hydroelastic_config=HydroelasticSDF.Config()) if hydro else {}))
    opts.update(BUF[mode]); solver = newton.solvers.SolverMuJoCo(model, **opts)
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    sub = 4 if hydro else cv.SUBSTEPS; h = 1 / 240 / sub
    obj_bodies = np.where(model.body_mass.numpy() < 0.1)[0]  # the 30 g objects (one per world)

    @wp.kernel
    def load(q: wp.array(dtype=wp.transform), qd: wp.array(dtype=wp.spatial_vector), mask: wp.array(dtype=float), out: wp.array(dtype=wp.spatial_vector)):
        i = wp.tid(); p = wp.transform_get_translation(q[i]); v = qd[i]
        out[i] = mask[i] * wp.spatial_vector(-300.0 * p[0] - 3.0 * v[0], -300.0 * p[1] - 3.0 * v[1], -5.0, 0.0, 0.0, 0.0)
    mask = np.zeros(model.body_count, np.float32); mask[obj_bodies] = 1.0; mk = wp.array(mask, dtype=float)

    def step(k):
        nonlocal s0, s1
        for _ in range(k):
            s0.clear_forces(); wp.launch(load, dim=model.body_count, inputs=[s0.body_q, s0.body_qd, mk], outputs=[s0.body_f])
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, h); s0, s1 = s1, s0
    build_s = time.perf_counter() - t0
    step(100 * sub); wp.synchronize()
    with wp.ScopedCapture() as cap: step(2)  # an even count, so the state buffers swap back
    wp.capture_launch(cap.graph); wp.synchronize()
    t1 = time.perf_counter()
    for _ in range(150 * sub): wp.capture_launch(cap.graph)
    wp.synchronize(); run_s = time.perf_counter() - t1
    steps = 300  # physics steps of 1/240 s
    d = solver.mjw_data; n = int(d.nacon.numpy()[0])
    adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
    f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
    active = int(sum(1 for k in range(n) if adr[k] >= 0 and f[adr[k]] > 1e-4))
    z = s0.body_q.numpy()[obj_bodies, 2]
    return {"pad": pad, "mode": mode, "worlds": nworld, "object": obj, "multiccd": bool(opts.get("enable_multiccd", False)), "build_s": build_s, "ms_per_step": run_s / steps * 1e3,
            "world_steps_per_s": nworld * steps / run_s, "mem_high_MB": wp.get_mempool_used_mem_high("cuda:0") / 2**20,
            "contacts_reported_per_world": n / nworld, "contacts_active_per_world": active / nworld,
            "buffer_use": n / (BUF[mode]["nconmax"] * nworld) if not mj else n / (BUF[mode]["nconmax"] * nworld),
            "depth_mm_median": float((R - np.median(z)) * 1e3), "finite": bool(np.isfinite(z).all())}


if __name__ == "__main__":
    if sys.argv[1] == "--one":
        print("RESULT " + json.dumps(one(sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5] if len(sys.argv) > 5 else "sphere"))); sys.exit(0)
    out = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}
    pads = sys.argv[2].split(",") if len(sys.argv) > 2 and sys.argv[2] else list(PADS)
    objs = sys.argv[3].split(",") if len(sys.argv) > 3 else ["sphere"]
    modes = os.environ.get("SIT_MODES", "point,hydro").split(",")
    worlds = {m: [int(w) for w in os.environ["SIT_WORLDS"].split(",")] for m in modes} if os.environ.get("SIT_WORLDS") else WORLDS
    for pad in pads:
      for obj in objs:
        for mode in modes:
            for w in worlds[mode]:
                k = f"{pad}|{mode}|W{w}" + ("" if obj == "sphere" else f"|{obj}")
                if k in out: continue
                p = subprocess.run([sys.executable, __file__, "--one", pad, mode, str(w), obj], capture_output=True, text=True, timeout=2400)
                line = [s for s in p.stdout.splitlines() if s.startswith("RESULT ")]
                out[k] = json.loads(line[-1][7:]) if line else {"pad": pad, "mode": mode, "worlds": w, "error": (p.stderr or "")[-500:]}
                r = out[k]
                print(k, ("ERROR " + r["error"][-160:].replace("\n", " ")) if "error" in r else f"{r['ms_per_step']:.3f} ms/step {r['world_steps_per_s']:.0f}/s mem {r['mem_high_MB']:.0f} MB contacts {r['contacts_reported_per_world']:.1f} active {r['contacts_active_per_world']:.1f} buffer {r['buffer_use']:.2f} depth {r['depth_mm_median']:.2f}", flush=True)
                json.dump(out, open(sys.argv[1], "w"), indent=1)
                if "error" in r: break
