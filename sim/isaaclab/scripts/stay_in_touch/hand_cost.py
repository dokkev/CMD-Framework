# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch Track E: the training cost of the three joint surfaces (pad-void-pad V1B, pad-joint-pad V1RB,
continuous pad V1CB) in the finger-walk training task, under scripted_walk.py's controller (contact throughout).

Run alone on the GPU. After the environment is built and reset, 100 warm-up control steps, a device synchronize,
then 300 timed control steps with a synchronize at the end. Recorded: build time, ms per control step, environment
steps per second, solver contacts per environment (MJWarp's nacon, averaged over the timed steps), and the process's
GPU memory (nvidia-smi).

    uv run python scripts/stay_in_touch/hand_cost.py --task CoDe-Finger-Walk-V1CB --num_envs 4096 \\
        --output logs/stay_in_touch/hand_cost_V1CB_4096.json physics=newton_mjwarp
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))


def gpu_mem_mb() -> float:
    out = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,used_memory", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout
    return float(sum(float(m) for p, m in (l.split(",") for l in out.strip().splitlines() if l) if int(p) == os.getpid()))


def main() -> None:
    t_start = time.perf_counter()
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--num_envs", type=int, default=4096)
    p.add_argument("--output", type=Path, required=True)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import torch
    import warp as wp

    import code_isaaclab.tasks  # noqa: F401
    from scripted_walk import ScriptedWalk

    cfg, _ = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    cfg.seed = 94000
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        u = env.unwrapped
        env.reset(seed=94000)
        policy = ScriptedWalk(u)
        from isaaclab_newton.physics import NewtonManager
        d = NewtonManager._solver.mjw_data
        obs = None

        def step(k, count=False):
            nonlocal obs
            nc = []
            for _ in range(k):
                a = policy(obs)
                obs, *_ = env.step(a)
                if count:
                    nc.append(int(d.nacon.numpy()[0]))
            return nc
        build_s = time.perf_counter() - t_start
        t0 = time.perf_counter(); step(100); wp.synchronize(); torch.cuda.synchronize(); warm_s = time.perf_counter() - t0
        t1 = time.perf_counter(); step(300); wp.synchronize(); torch.cuda.synchronize(); run_s = time.perf_counter() - t1
        nc = step(50, count=True)  # contacts counted apart, so the host reads do not enter the timing
        out = {"task": args.task, "num_envs": u.num_envs, "decimation": cfg.decimation, "sim_dt": cfg.sim.dt,
               "build_s": build_s, "warmup100_s": warm_s, "ms_per_control_step": run_s / 300 * 1e3,
               "env_steps_per_s": u.num_envs * 300 / run_s, "contacts_per_env": sum(nc) / len(nc) / u.num_envs,
               "gpu_mem_MB": gpu_mem_mb(), "torch_max_alloc_MB": torch.cuda.max_memory_allocated() / 2**20}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(out, indent=1))
        print("HAND_COST", json.dumps(out), flush=True)
        env.close()


if __name__ == "__main__":
    main()
