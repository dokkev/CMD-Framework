"""Zero-action rest check of the Baoding task: the balls' heights above the palm face and distance from the pair
centre over a few seconds (no policy)."""
import argparse
import sys


def main() -> int:
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser()
    p.add_argument("--task", required=True)
    p.add_argument("--num_envs", type=int, default=16)
    p.add_argument("--steps", type=int, default=60)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra
    import gymnasium as gym
    import torch

    import code_isaaclab.tasks  # noqa: F401
    from code_isaaclab.tasks.baoding import mdp

    cfg, _ = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        u = env.unwrapped
        env.reset(seed=0)
        act = torch.zeros(u.num_envs, u.action_manager.total_action_dim, device=u.device)
        for t in range(args.steps):
            _, _, term, trunc, _ = env.step(act)
            if t % 6 == 0 or term.any():
                a = mdp.ball_pos(u, "ball_a"); b = mdp.ball_pos(u, "ball_b")
                print(f"t={t:3d} za={a[:, 2].mean().item()*1e3:7.2f} zb={b[:, 2].mean().item()*1e3:7.2f} "
                      f"xya={a[0, :2].cpu().numpy().round(4)*1e3} xyb={b[0, :2].cpu().numpy().round(4)*1e3} "
                      f"terminated={int(term.sum())}")
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
