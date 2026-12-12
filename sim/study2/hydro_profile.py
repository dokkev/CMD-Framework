"""SiT co-design Track A: where Newton 1.9's hydroelastic contact spends its time, and what coarser settings cost in
fidelity (GPU, MuJoCo-Warp 4.1 solver, environment ``sim/``).

Scene: one pad from the SSoT (``scenes.newton_pad``) and one rigid object held in orientation (large inertia) and
pressed by its weight (mass = F / g, F = 5 N), replicated over N worlds. Hydroelastic: pad kh 1e9 Pa/m, object 1e11;
SDF settings varied for the pad only (primitives: ``sdf_max_resolution`` and narrow band on the shape config; hulls:
``build_sdf``), the object's kept at resolution 64, band +-6 mm. Solver as the Study 2 hydro scenes (Newton,
implicitfast, elliptic, 20 iterations, impratio 10), dt 1/240 s split into ``substeps``.

Per configuration: settle 120 steps; time 60 steps with one synchronisation at each end (world-steps/s); then 10
steps under ``wp.ScopedTimer(cuda_filter=TIMING_KERNEL)``, kernel time summed by stage (by defining module: broad phase,
hydroelastic contact-surface generation, contact reduction, other collision, MuJoCo-Warp, Newton glue) and the host
overhead share (1 - kernel time / wall time); depth of world 0 (object bottom below the pad top, mean of
the last 30 settle steps); peak memory from Warp's mempool when available.

    uv run python study2/hydro_profile.py out.json [--quick]
"""

from __future__ import annotations

import json
import re
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import scenes  # noqa: E402,F401

MM = 1e-3
F_LOAD = 5.0


def build(pad_name, obj, worlds, res, band, reduce, substeps, deterministic=False):
    import newton
    import warp as wp
    from newton.geometry import HydroelasticSDF

    from core.contact_surface import pad
    from scenes.newton_pad import add_pad_shapes

    def cfg(kind, mesh=False):
        c = newton.ModelBuilder.ShapeConfig(mu=1.3 if kind == "pad" else 0.5, margin=0.0, gap=0.001, density=1.0)
        c.is_hydroelastic = True; c.kh = 1e9 if kind == "pad" else 1e11
        if not mesh:
            c.sdf_max_resolution = res if kind == "pad" else 64
            c.sdf_narrow_band_range = (-band, band) if kind == "pad" else (-0.006, 0.006)
        return c

    one = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    R = 10 * MM if obj == "sphere" else 5 * MM
    body = one.add_body(xform=wp.transform((0.0, 0.0, R + 0.0003), wp.quat_identity()))
    if obj == "sphere":
        one.add_shape_sphere(body, radius=R, cfg=cfg("obj"))
    else:
        one.add_shape_box(body, hx=R, hy=R, hz=R, cfg=cfg("obj"))
    m = F_LOAD / 9.81
    one.body_mass[body] = m; one.body_inv_mass[body] = 1 / m
    one.body_inertia[body] = wp.mat33(10, 0, 0, 0, 10, 0, 0, 0, 10); one.body_inv_inertia[body] = wp.mat33(0.1, 0, 0, 0, 0.1, 0, 0, 0, 0.1)
    spec = pad(pad_name)
    add_pad_shapes(one, spec, cfg, True, body=-1, sdf=dict(max_resolution=res, narrow_band_range=(-band, band), margin=0.005))
    g = spec.geometry
    one.add_shape_box(-1, xform=wp.transform((0.0, 0.0, -g.thickness_mm * MM - 0.005), wp.quat_identity()),
                      hx=g.length_mm * MM / 2, hy=g.width_mm * MM / 2, hz=0.005, cfg=cfg("rigid"))
    main = newton.ModelBuilder(gravity=(0.0, 0.0, -9.81))
    main.replicate(one, worlds)
    model = main.finalize()
    hc = HydroelasticSDF.Config(reduce_contacts=reduce)
    kw = dict(sdf_hydroelastic_config=hc)
    if deterministic:
        kw["deterministic"] = wp.DeterministicMode.ON if hasattr(wp, "DeterministicMode") else True
    pipe = newton.CollisionPipeline(model, **kw)
    solver = newton.solvers.SolverMuJoCo(model, use_mujoco_contacts=False, solver="newton", integrator="implicitfast", cone="elliptic",
                                         iterations=20, ls_iterations=50, impratio=10.0, njmax=600, nconmax=300)
    return model, pipe, solver, R


_SRC = None


def stage_of(name):
    """Stage by the source module that defines the kernel: broad phase, hydroelastic contact-surface generation (SDF
    queries, iso-surface, contact generation), contact reduction, other collision, MuJoCo-Warp (dynamics and solver),
    other (Newton glue)."""
    global _SRC
    import os
    import newton
    import mujoco_warp
    if _SRC is None:
        _SRC = {}
        for root in (os.path.dirname(newton.__file__), os.path.dirname(mujoco_warp.__file__)):
            for dp, _, fs in os.walk(root):
                for fn in fs:
                    if fn.endswith(".py"):
                        p = os.path.join(dp, fn)
                        _SRC[p] = open(p, errors="replace").read()
    core = re.sub(r"^(forward|backward) kernel ", "", name)
    core = re.sub(r"_[0-9a-f]{8}$", "", core)
    tokens = [t for t in re.split(r"__locals__", core) if t]
    for p, txt in _SRC.items():
        if any(f"def {t}" in txt or f"def {t.removeprefix('get_').removeprefix('create_')}" in txt for t in tokens):
            if "mujoco_warp" in p:
                return "mujoco_warp"
            if "broad_phase" in p:
                return "broad"
            if "contact_reduction" in p:
                return "reduction"
            if "sdf_hydroelastic" in p:
                return "hydro_surface"
            if "geometry" in p:
                return "collision_other"
            return "newton_other"
    return "unknown"


def run(pad_name, obj, worlds, res, band, reduce, substeps, deterministic=False):
    import warp as wp
    t_build = time.time()
    model, pipe, solver, R = build(pad_name, obj, worlds, res, band, reduce, substeps, deterministic)
    t_build = time.time() - t_build
    s0, s1, ctl = model.state(), model.state(), model.control(); con = pipe.contacts()
    h = 1 / 240 / substeps

    def step():
        nonlocal s0, s1
        for _ in range(substeps):
            pipe.collide(s0, con); solver.step(s0, s1, ctl, con, h); s0, s1 = s1, s0

    zs = []
    for k in range(120):
        step()
        if k >= 90:
            zs.append(float(s0.body_q.numpy()[0][2]))
    wp.synchronize()
    t = time.perf_counter()
    for _ in range(60):
        step()
    wp.synchronize()
    wall = time.perf_counter() - t
    graph_wall = None  # the same 60 steps replayed from a CUDA graph of two steps (no per-kernel host launch)
    try:
        with wp.ScopedCapture() as cap:
            step(); step()
        wp.capture_launch(cap.graph); wp.synchronize()
        t = time.perf_counter()
        for _ in range(30):
            wp.capture_launch(cap.graph)
        wp.synchronize()
        graph_wall = time.perf_counter() - t
    except Exception as e:  # noqa: BLE001
        graph_error = f"{type(e).__name__}: {str(e)[:200]}"
    else:
        graph_error = None
    sums = defaultdict(float); names = defaultdict(float)
    with wp.ScopedTimer("k", print=False, cuda_filter=wp.TIMING_KERNEL, synchronize=True) as timer:
        for _ in range(10):
            step()
    for r_ in timer.timing_results:
        sums[stage_of(r_.name)] += r_.elapsed; names[r_.name] += r_.elapsed
    tot = sum(sums.values()) or 1.0
    top = sorted(names.items(), key=lambda kv: -kv[1])[:8]
    z = np.array(zs)
    mem = None
    try:
        mem = int(wp.get_mempool_used_mem_high(wp.get_device())) / 2**20
    except Exception:
        pass
    return {"pad": pad_name, "obj": obj, "worlds": worlds, "sdf_res": res, "band_mm": band / MM, "reduce": reduce, "substeps": substeps,
            "deterministic": deterministic, "build_s": t_build, "world_steps_per_s": worlds * 60 / wall, "ms_per_step": wall / 60 * 1e3,
            "kernel_share": {k: v / tot for k, v in sums.items()}, "kernel_ms_per_step": tot / 10,
            "host_overhead_share": max(0.0, 1 - (tot / 10) / (wall / 60 * 1e3)),
            "graph_world_steps_per_s": worlds * 60 / graph_wall if graph_wall else None, "graph_error": graph_error, "top_kernels": [(n, v / 10) for n, v in top],
            "depth_mm": float((R - z.mean()) / MM), "depth_std_mm": float(z.std() / MM), "finite": bool(np.isfinite(z).all()),
            "nacon_world0": None, "mem_high_MiB": mem}


def main():
    import newton
    import warp as wp
    path = Path(sys.argv[1]); quick = "--quick" in sys.argv
    out = json.loads(path.read_text()) if path.exists() else {}
    out["_meta"] = {"newton": newton.__version__, "warp": wp.__version__, "F_N": F_LOAD, "script": "sim/study2/hydro_profile.py"}
    confs = []
    if quick:
        confs = [("C", "cube", 64, 64, 0.006, True, 4)]
    elif "--dense" not in sys.argv:  # sparse first: the extremes of resolution and substeps, three pads, the scaling ends
        for p in ("C", "W", "bump"):
            confs += [(p, "cube", 256, 64, 0.006, True, 4), (p, "cube", 256, 32, 0.006, True, 4), (p, "cube", 256, 64, 0.006, True, 1)]
        confs += [("C", "cube", 256, 64, 0.006, False, 4)]
        for n in (1, 1024):
            confs += [("C", "cube", n, 64, 0.006, True, 4), ("C", "cube", n, 32, 0.006, True, 1)]
    else:
        for p, o in (("C", "cube"), ("flat", "cube"), ("W", "cube"), ("bump", "cube"), ("C", "sphere")):
            for res in (64, 48, 32, 24):
                confs.append((p, o, 256, res, 0.006, True, 4))
            for sub in (2, 1):
                confs.append((p, o, 256, 64, 0.006, True, sub))
            confs.append((p, o, 256, 64, 0.003, True, 4))
            confs.append((p, o, 256, 64, 0.006, False, 4))
        for n in (1, 64, 1024, 4096):
            confs.append(("C", "cube", n, 64, 0.006, True, 4))
            confs.append(("C", "cube", n, 32, 0.006, True, 2))
    for c in confs:
        key = "|".join(map(str, c))
        if key in out:
            continue
        try:
            r = run(*c)
        except Exception as e:
            r = {"error": f"{type(e).__name__}: {str(e)[:300]}"}
        out[key] = r
        if "error" in r:
            print(key, "ERROR", r["error"][:160], flush=True)
        else:
            print(f"{key:36s} {r['world_steps_per_s']:10.0f} w-steps/s graph {r['graph_world_steps_per_s'] or 0:10.0f}  {r['ms_per_step']:7.2f} ms/step  depth {r['depth_mm']:.3f}±{r['depth_std_mm']:.3f}  "
                  + " ".join(f"{k} {v:.2f}" for k, v in sorted(r['kernel_share'].items())) + f"  mem {r['mem_high_MiB']}", flush=True)
        path.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
