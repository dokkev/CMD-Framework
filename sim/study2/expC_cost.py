"""SiT Study 2, Experiment C4: coupon-level cost of the strategies at a matched workload (GPU).

Point contact (MuJoCo-Warp 4.1 from the coupon MJCF, no Newton): F multi-CCD off, F multi-CCD on, W, bump_s6; the block
(16 x 16 x 8 mm) resting on the pad with its weight raised to 5 N (mass F/g), pose held but for its height (z_only),
the Drake-calibrated time constant, dt 1/240 s. Hydroelastic (Newton 1.9): F with the Study 2 SDF setting (64, +-6 mm)
and a cheaper one (32, +-1 mm), 4 substeps (``hydro_profile.run``; a cube on the pad). Per strategy: N = 1024 and 4096
worlds; warm-up 60 steps, then 120 steps replayed from a CUDA graph; world-steps/s and wall time per simulated second,
contacts per world (nacon / N), and peak memory from Warp's mempool.

    uv run python study2/expC_cost.py out.json
"""

from __future__ import annotations

import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
DATA = HERE.parents[1] / "report/SiT/data"
CAL = json.loads((DATA / "study2_calibration_native_drake_mj41.json").read_text())


def point_case(p, mc, nworld):
    import mujoco
    import mujoco_warp as mjw
    import warp as wp
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    tc = CAL[f"{p}|mccd{mc}"]["timeconst_calibrated_s"]
    sc = CouponScene(pad=pad(p), obj=ObjectSpec("box", (8e-3, 8e-3, 4e-3), mass=5.0 / 9.81), fixture="z_only", obj_z=4e-3 + 0.2e-3,
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=tc))
    m = mujoco.MjModel.from_xml_string(to_mjcf(sc)); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    wm = mjw.put_model(m); wd = mjw.put_data(m, d, nworld=nworld, nconmax=64, njmax=512)
    for _ in range(60):
        mjw.step(wm, wd)
    wp.synchronize()
    with wp.ScopedCapture() as cap:
        mjw.step(wm, wd)
    t = time.perf_counter()
    for _ in range(120):
        wp.capture_launch(cap.graph)
    wp.synchronize(); wall = time.perf_counter() - t
    nacon = int(wd.nacon.numpy()[0])
    try:
        mem = wp.get_mempool_used_mem_high(wp.get_device()) / 2**20
    except Exception:
        mem = None
    return {"world_steps_per_s": nworld * 120 / wall, "wall_s_per_sim_s": wall / (120 * m.opt.timestep), "contacts_per_world": nacon / nworld,
            "mempool_high_MiB": mem, "ngeom": int(m.ngeom)}


def main():
    import warp as wp
    out = {"_meta": {"script": "sim/study2/expC_cost.py", "warp": wp.__version__}}
    for p, mc in (("F", 0), ("F", 1), ("W", 0), ("bump_s6", 0)):
        for n in (1024, 4096):
            try:
                r = point_case(p, mc, n)
            except Exception as e:  # noqa: BLE001
                r = {"error": f"{type(e).__name__}: {str(e)[:200]}"}
            out[f"point|{p}|mccd{mc}|n{n}"] = r
            print(f"point {p:8s} mccd{mc} n{n:5d}: " + (f"{r['world_steps_per_s']:10.0f} w-steps/s  {r['wall_s_per_sim_s']:.3f} s/sim-s  {r['contacts_per_world']:.1f} contacts/world  mem {r['mempool_high_MiB']}" if "error" not in r else r["error"]), flush=True)
            Path(sys.argv[1]).write_text(json.dumps(out, indent=1, default=float))
    import hydro_profile as hp
    for res, band in ((64, 0.006), (32, 0.001)):
        for n in (1024, 4096):
            try:
                r = hp.run("F", "cube", n, res, band, True, 4)
                r = {"world_steps_per_s_graph": r["graph_world_steps_per_s"], "world_steps_per_s_nograph": r["world_steps_per_s"], "depth_mm": r["depth_mm"],
                     "mem_high_MiB": r["mem_high_MiB"], "kernel_share": r["kernel_share"], "substeps": 4}
            except Exception as e:  # noqa: BLE001
                r = {"error": f"{type(e).__name__}: {str(e)[:200]}"}
            out[f"hydro|F|res{res}|band{band * 1e3:g}|n{n}"] = r
            print(f"hydro F res{res} band{band*1e3:g} n{n}: " + (f"{r['world_steps_per_s_graph'] or 0:10.0f} w-steps/s (graph)  depth {r['depth_mm']:.3f}  mem {r['mem_high_MiB']}" if "error" not in r else r["error"]), flush=True)
            Path(sys.argv[1]).write_text(json.dumps(out, indent=1, default=float))


if __name__ == "__main__":
    main()
