# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Throughput and stability of the ARISTO Jenga pull under a scripted pull, for choosing the time step. Settings by
environment variable: BENCH_N (envs, 1024), BENCH_DT (1/dt in Hz, 240), BENCH_DEC (decimation, 8), BENCH_SUB
(Newton substeps, 2), BENCH_LAYERS (tower layers, 9).

    BENCH_DT=120 BENCH_DEC=4 uv run python scripts/aristo/bench.py
"""

from __future__ import annotations

import argparse
import contextlib
import os
import sys
import time

import gymnasium as gym
import torch


def main() -> int:
    from isaaclab.app import add_launcher_args

    from isaaclab_tasks.utils import setup_preset_cli

    p = argparse.ArgumentParser()
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, sys.argv[1:])
    sys.argv = [sys.argv[0]] + hydra
    n, hz = int(os.environ.get("BENCH_N", 1024)), float(os.environ.get("BENCH_DT", 240))
    dec, sub = int(os.environ.get("BENCH_DEC", 8)), int(os.environ.get("BENCH_SUB", 2))
    layers = int(os.environ.get("BENCH_LAYERS", 9))
    from isaaclab.app import launch_simulation

    from isaaclab_tasks.utils import resolve_task_config

    import code_isaaclab.tasks  # noqa: F401
    import code_isaaclab.tasks.aristo_jenga.env_cfg as E
    from code_isaaclab.tasks.aristo_jenga import mdp

    E.LAYERS = layers
    cfg, _ = resolve_task_config("CoDe-Aristo-Jenga-Pull", "")
    cfg.scene.num_envs, cfg.sim.dt, cfg.decimation = n, 1 / hz, dec
    cfg.sim.render_interval = dec
    cfg.sim.physics.num_substeps = sub
    for k in ("nconmax", "njmax"):
        if os.environ.get(f"BENCH_{k.upper()}"):
            setattr(cfg.sim.physics.solver_cfg, k, int(os.environ[f"BENCH_{k.upper()}"]))
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), contextlib.ExitStack() as st:
        env = gym.make("CoDe-Aristo-Jenga-Pull", cfg=cfg)
        st.callback(env.close)
        env.reset(seed=0)
        u = env.unwrapped
        a = torch.zeros(u.num_envs, u.action_manager.total_action_dim, device=u.device)
        a[:, 0] = -0.3
        for _ in range(5):
            env.step(a)
        torch.cuda.synchronize()
        t = time.time()
        for _ in range(32):
            env.step(a)
        torch.cuda.synchronize()
        dt = time.time() - t
        print(f"RESULT n={n} ncon={cfg.sim.physics.solver_cfg.nconmax} nj={cfg.sim.physics.solver_cfg.njmax} dt=1/{hz:g} dec={dec} sub={sub} layers={layers}: {dt:.1f} s per 32 steps, "
              f"{32 * n / dt:.0f} env-steps/s, out_mm {float(mdp.out_m(u).mean() * 1e3):.1f}, "
              f"shift_mm {float(mdp.tower_shift(u).amax(1).mean() * 1e3):.2f}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
