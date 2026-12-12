"""SiT Study 2 Experiment E6: coupon-level cost of every point-contact configuration at one matched workload (GPU).

Same benchmark as Experiment C4 (``expC_cost.point_case``: block 16 x 16 x 8 mm resting on the pad at 5 N, z_only fixture,
dt 1/240 s, warm-up 60 steps, 120 steps replayed from a CUDA graph, MuJoCo-Warp 4.1, nconmax 64, njmax 512), but with the
nominal time constant (12 ms) for every configuration so the workload does not depend on a per-pad calibration; each
case in its own process (peak memory comparable). Adds the constraint rows per world (nefc / N).

    uv run python study2/expE_cost.py out.json                 # all cases, one subprocess each
    uv run python study2/expE_cost.py out.json --one PAD MC N   # one case (internal)
"""

import dataclasses
import json
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
CASES = [("C", 0), ("C", 1), ("F", 0), ("F", 1), ("flat", 0), ("flat", 1), ("W", 0), ("W", 1), ("bump", 0), ("bump_s6", 0), ("bump_s6", 1),
         ("bump_s6_mesh16", 0), ("bump_s6_mesh16", 1), ("flat_hull", 0), ("flat_hull", 1)]


def one(p, mc, nworld):
    import mujoco
    import mujoco_warp as mjw
    import warp as wp
    from core.contact_surface import pad
    from scenes.coupon import CouponScene, ObjectSpec
    from scenes.mjcf import to_mjcf
    from scenes.physics import TRAINING
    sc = CouponScene(pad=pad(p), obj=ObjectSpec("box", (8e-3, 8e-3, 4e-3), mass=5.0 / 9.81), fixture="z_only", obj_z=4e-3 + 0.2e-3,
                     physics=dataclasses.replace(TRAINING, multiccd=bool(mc), timeconst_s=0.012))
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
    nacon = int(wd.nacon.numpy()[0]); nefc = wd.nefc.numpy()
    mem = wp.get_mempool_used_mem_high(wp.get_device()) / 2**20
    return {"world_steps_per_s": nworld * 120 / wall, "sim_s_per_wall_s": nworld * 120 * m.opt.timestep / wall, "contacts_per_world": nacon / nworld,
            "efc_rows_per_world": float(nefc.sum() / nworld) if nefc.size > 1 else float(nefc[0]) / nworld,
            "contact_buffer_use": nacon / (64 * nworld), "mempool_high_MiB": mem, "ngeom": int(m.ngeom), "timestep_s": m.opt.timestep, "steps": 120}


def main():
    if "--one" in sys.argv:
        i = sys.argv.index("--one"); p, mc, n = sys.argv[i + 1], int(sys.argv[i + 2]), int(sys.argv[i + 3])
        print("RESULT" + json.dumps(one(p, mc, n))); return
    path = Path(sys.argv[1]); out = json.loads(path.read_text()) if path.exists() else {}
    import warp as wp
    out["_meta"] = {"script": "sim/study2/expE_cost.py", "warp": wp.__version__, "workload": "block16 at 5 N on the pad, z_only, tau 12 ms, dt 1/240, 120 graph steps",
                    "gpu": subprocess.run(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], capture_output=True, text=True).stdout.strip()}
    for p, mc in CASES:
        for n in (1024, 4096):
            key = f"point|{p}|mccd{mc}|n{n}"
            if key in out and "error" not in out[key]:
                continue
            r = subprocess.run([sys.executable, __file__, "--one", p, str(mc), str(n)], capture_output=True, text=True)
            line = next((ln for ln in r.stdout.splitlines() if ln.startswith("RESULT")), None)
            out[key] = json.loads(line[6:]) if line else {"error": (r.stderr or "")[-300:]}
            print(key, {k: round(v, 3) if isinstance(v, float) else v for k, v in out[key].items()}, flush=True)
            path.write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
