# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Deterministic evaluation of an ARISTO Jenga checkpoint: one episode per env (the policy mean, no exploration noise).
Reports the success and failure rates, the time to success and the largest tower displacement seen before the end.

    uv run --extra rsl-rl python scripts/aristo/eval.py --task CoDe-Aristo-Jenga-Pull --checkpoint <model.pt>
"""

from __future__ import annotations

import argparse
import json
import sys
from importlib.metadata import version
from pathlib import Path


def main() -> int:
    from isaaclab.app import add_launcher_args, launch_simulation

    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--checkpoint", type=Path, required=True)
    p.add_argument("--num_envs", type=int, default=512)
    p.add_argument("--eval_seed", type=int, default=94000)
    p.add_argument("--output", type=Path)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import torch

    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg

    import code_isaaclab.tasks  # noqa: F401
    from code_isaaclab.tasks.aristo_jenga import mdp

    cfg, agent = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    cfg.seed = agent.seed = args.eval_seed
    agent = handle_deprecated_rsl_rl_cfg(agent, version("rsl-rl-lib"))
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        u = env.unwrapped
        wrapped = RslRlVecEnvWrapper(env)
        runner = create_rsl_rl_runner(wrapped, agent)
        runner.load(str(args.checkpoint), load_cfg={"actor": True}, map_location=wrapped.device)
        policy = runner.get_inference_policy(device=wrapped.device)
        env.reset(seed=args.eval_seed)
        obs = wrapped.get_observations()
        n, dev = u.num_envs, u.device
        active = torch.ones(n, dtype=torch.bool, device=dev)
        outcome = torch.zeros(n, dtype=torch.long, device=dev)  # 0 time out, 1 success, 2 failed
        t_end = torch.full((n,), float("nan"), device=dev)
        shift_max = torch.zeros(n, device=dev)
        grip = torch.zeros(n, device=dev)
        steps = int(wrapped.max_episode_length)
        for k in range(steps):
            shift_max = torch.where(active, torch.maximum(shift_max, mdp.tower_shift(u).amax(1)), shift_max)
            grip = torch.where(active, torch.maximum(grip, mdp.touch_forces(u).norm(dim=-1).amax(1)), grip)
            obs, _, dones, _ = wrapped.step(policy(obs))
            tm = u.termination_manager
            succ, fail = tm.get_term("success").bool(), tm.get_term("failed").bool()
            done = dones.bool() & active
            outcome = torch.where(done & succ, 1, torch.where(done & fail, 2, outcome))
            t_end = torch.where(done, (k + 1) * u.step_dt, t_end)
            active &= ~done
            if not active.any():
                break
        s = outcome == 1
        res = {
            "checkpoint": str(args.checkpoint), "task": args.task, "num_envs": n, "eval_seed": args.eval_seed,
            "success_rate": float(s.float().mean()), "fail_rate": float((outcome == 2).float().mean()),
            "timeout_rate": float((outcome == 0).float().mean()),
            "time_to_success_s_mean": float(t_end[s].mean()) if s.any() else None,
            "tower_shift_mm_p50_p90_max": [float(v) * 1e3 for v in
                                           torch.quantile(shift_max, torch.tensor([0.5, 0.9, 1.0], device=dev))],
            "peak_grip_N_p50": float(grip.median()),
        }  # fmt: skip
        print("EVAL " + json.dumps(res), flush=True)
        env.close()
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(res, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
