# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Smoke test of the ARISTO Jenga tasks without a policy: ``zero`` (hold the pinch), ``pull`` (a scripted pull, the
hand's x action at -``--speed``) or ``push`` (+``--speed``). Prints the target's ``out_m``, the tower's largest block
displacement, the three fingertip forces and the reward and termination terms.

    uv run python scripts/aristo/smoke.py --task CoDe-Aristo-Jenga-Pull --policy pull --num_envs 4 --steps 240
"""

from __future__ import annotations

import argparse
import contextlib
import sys

import gymnasium as gym
import torch


def main() -> int:
    from isaaclab.app import add_launcher_args

    from isaaclab_tasks.utils import setup_preset_cli

    p = argparse.ArgumentParser()
    p.add_argument("--task", default="CoDe-Aristo-Jenga-Pull")
    p.add_argument("--policy", choices=("zero", "pull", "push", "noise"), default="zero")
    p.add_argument("--speed", type=float, default=0.5, help="hand x action magnitude (1 = 2 mm per 1/30 s step)")
    p.add_argument("--num_envs", type=int, default=4)
    p.add_argument("--press_mm", type=float, default=0.0, help="lower the hand this far over the first 5 steps")
    p.add_argument("--steps", type=int, default=150)
    p.add_argument("--every", type=int, default=15)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, sys.argv[1:])
    sys.argv = [sys.argv[0]] + hydra
    from isaaclab.app import launch_simulation

    from isaaclab_tasks.utils import resolve_task_config

    import code_isaaclab.tasks  # noqa: F401
    from code_isaaclab.tasks.aristo_jenga import mdp

    cfg, _ = resolve_task_config(args.task, "")
    cfg.scene.num_envs = args.num_envs
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), contextlib.ExitStack() as stack:
        env = gym.make(args.task, cfg=cfg)
        stack.callback(env.close)
        env.reset(seed=0)
        u = env.unwrapped
        a = torch.zeros(u.num_envs, u.action_manager.total_action_dim, device=u.device)
        if args.policy != "zero":
            a[:, 0] = -args.speed if args.policy == "pull" else args.speed
        names = u.scene["robot"].joint_names
        print("joints", names)
        print("tower bodies", len(u.scene["tower"].body_names), "action dim", a.shape[1])
        ret = torch.zeros(u.num_envs, device=u.device)
        sen = u.scene.sensors["touch"]
        for k in ("filter_prim_paths_expr",):
            print("touch filters (cfg)", getattr(sen.cfg, k))
        for k in dir(sen):
            if "filter" in k.lower() or "body_names" in k.lower():
                with contextlib.suppress(Exception):
                    print("touch", k, getattr(sen, k) if not callable(getattr(sen, k)) else "")
        tn = u.scene["tower"].body_names
        for t in range(args.steps):
            if args.press_mm:
                a[:, 2] = -args.press_mm / 5 / 1.0 if t < 5 else 0.0  # z action 1 = 1 mm per step
            if args.policy == "noise":
                a = 0.3 * torch.randn(u.num_envs, u.action_manager.total_action_dim, device=u.device)
            _, r, term, trunc, _ = env.step(a)
            ret += r
            if t % args.every == 0 or (term | trunc).any():
                f = mdp.touch_forces(u).norm(dim=-1)
                disp = mdp.tower_shift(u).amax(dim=1)
                hx = u.scene["robot"].data.joint_pos
                hx = (hx if isinstance(hx, torch.Tensor) else hx.torch)[:, names.index("float_x")]
                print(f"t={t:3d} out_mm={[round(v, 1) for v in (mdp.out_m(u) * 1e3).tolist()]} "
                      f"tower_max_mm={[round(v, 2) for v in (disp * 1e3).tolist()]} "
                      f"F_idx/mid/thb={[[round(v, 2) for v in row] for row in f[:2].tolist()]} "
                      f"hand_x_mm={[round(v, 1) for v in (hx * 1e3).tolist()[:2]]} "
                      f"tilt_deg={[round(v, 1) for v in torch.rad2deg(mdp.target_tilt(u)).tolist()[:2]]} "
                      f"term={term.tolist()} ret={[round(v, 1) for v in ret.tolist()]}", flush=True)
        d = mdp.tower_disp(u)[0]
        top = d.norm(dim=-1).argsort(descending=True)[:5]
        for nm in ("b3_0", "b4_0", "b4_2", "b5_1"):
            print("settle", nm, [round(v, 2) for v in (d[tn.index(nm)] * 1e3).tolist()])
        print("largest tower displacements env0 (mm):", [(tn[i], [round(v, 2) for v in (d[i] * 1e3).tolist()]) for i in top.tolist()])
        for k in range(9):
            ids = [i for i, nm in enumerate(tn) if nm.startswith(f"b{k}_")]
            print(f"layer {k} dx_mm", [round(v, 2) for v in (d[ids, 0] * 1e3).tolist()])
        tp = mdp.target_pos(u)[0]
        print("target pos (mm)", [round(v, 1) for v in (tp * 1e3).tolist()])
        terms = u.reward_manager._episode_sums if hasattr(u.reward_manager, "_episode_sums") else {}
        print({k: round(float(v.mean()), 2) for k, v in terms.items()})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
