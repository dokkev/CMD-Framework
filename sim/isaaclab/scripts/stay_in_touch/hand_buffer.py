# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""SiT Study 2: full-hand contact buffer check. Runs a finger-walk hand under scripted_walk.py's controller and, at
every control step, counts per environment the contacts MuJoCo-Warp reports (including inactive candidates within
the geoms' gap) and those carrying force (normal constraint force > 1e-4 N), against the hand's contact buffer
(nconmax per world). Overflow means candidate contacts beyond the buffer are dropped.

    uv run python scripts/stay_in_touch/hand_buffer.py --task CoDe-Finger-Walk-V1CB-Eval --num_envs 64 \\
        --output logs/stay_in_touch/hand_buffer_V1CB.json physics=newton_mjwarp
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))


def main() -> None:
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--num_envs", type=int, default=64)
    p.add_argument("--steps", type=int, default=300)
    p.add_argument("--output", type=Path, required=True)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import numpy as np
    import torch

    import code_isaaclab.tasks  # noqa: F401
    from scripted_walk import ScriptedWalk

    cfg, _ = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        u = env.unwrapped
        env.reset(seed=94000)
        policy = ScriptedWalk(u)
        from isaaclab_newton.physics import NewtonManager
        solver = NewtonManager._solver
        d = solver.mjw_data
        nconmax_total = int(d.contact.dist.shape[0])
        nworld = u.num_envs
        per_world_cap = nconmax_total / nworld
        rep, act, total = [], [], []
        obs = None
        for _ in range(args.steps):
            obs, *_ = env.step(policy(obs))
            n = int(d.nacon.numpy()[0])
            total.append(n)
            if n == 0:
                rep.append(np.zeros(nworld)); act.append(np.zeros(nworld)); continue
            wid = d.contact.worldid.numpy()[:n]
            adr = d.contact.efc_address.numpy()[:n]; adr = adr[:, 0] if adr.ndim == 2 else adr
            f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
            active = np.array([adr[k] >= 0 and f[adr[k]] > 1e-4 for k in range(n)])
            rep.append(np.bincount(wid, minlength=nworld)); act.append(np.bincount(wid[active], minlength=nworld))
        rep, act = np.array(rep), np.array(act)
        out = {"task": args.task, "num_envs": nworld, "steps": args.steps, "nconmax_total": nconmax_total,
               "nconmax_per_world": per_world_cap, "total_reported_max": int(max(total)),
               "overflow_steps_frac": float(np.mean(np.array(total) >= nconmax_total)),
               "reported_per_env": {"median": float(np.median(rep)), "p99": float(np.percentile(rep, 99)), "max": float(rep.max())},
               "active_per_env": {"median": float(np.median(act)), "p99": float(np.percentile(act, 99)), "max": float(act.max())},
               "env_steps_over_cap_frac": float((rep >= per_world_cap).mean())}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(out, indent=1))
        print("HAND_BUFFER", json.dumps(out), flush=True)
        env.close()


if __name__ == "__main__":
    main()
