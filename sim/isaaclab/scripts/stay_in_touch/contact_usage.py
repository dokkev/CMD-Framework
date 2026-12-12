# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""SiT Study 3: how a trained finger-walk policy uses contact (instruction §5.3). One deterministic 10 s episode per
environment (eval_walk.py's protocol); after every control step the MuJoCo-Warp contacts on the object are read back
and classified by the other geom: pad (``*_pad``), rigid (any other hand geom), else.

Per environment and step: force-carrying (normal constraint force > 1e-4 N) pad and rigid contacts, the total normal
force on the object, the deepest penetration on a pad and on a rigid geom, the largest tangential slip speed at a
force-carrying pad contact (the relative velocity of the object and the pad's body at the contact point, in the
contact's tangent plane), the object's angular speed, and whether it is still in play. Summaries: distributions over
in-play steps, the share of steps sliding faster than 5 and 20 mm/s (SiT Study 2 S2-19: support is lost when sliding
above about 5 mm/s), rigid-contact share, contact-count changes per second. Per-step arrays go to an ``.npz``.

    CODE_MULTICCD=1 uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-V1EC-Eval \\
        --checkpoint <model.pt> --num_envs 64 --output logs/stay_in_touch/s3_pilot/usage_V1ECm1s20.json physics=newton_mjwarp
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from importlib.metadata import version
from pathlib import Path


def main() -> int:
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--checkpoint", type=Path, default=None)
    p.add_argument("--scripted", action="store_true", help="scripted_walk.py's controller in place of a policy (no learning)")
    p.add_argument("--num_envs", type=int, default=64)
    p.add_argument("--eval_seed", type=int, default=94000)
    p.add_argument("--output", type=Path, required=True)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import mujoco
    import numpy as np
    import torch

    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg

    import code_isaaclab.tasks  # noqa: F401
    from code_isaaclab.tasks.finger_walk.mdp import walk_goal

    cfg, agent = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    cfg.seed = agent.seed = args.eval_seed
    agent = handle_deprecated_rsl_rl_cfg(agent, version("rsl-rl-lib"))
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        u = env.unwrapped
        wrapped = RslRlVecEnvWrapper(env)
        if args.scripted:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from scripted_walk import ScriptedWalk
            env.reset(seed=args.eval_seed)
            policy = ScriptedWalk(u)
        else:
            runner = create_rsl_rl_runner(wrapped, agent)
            runner.load(str(args.checkpoint), load_cfg={"actor": True}, map_location=wrapped.device)
            policy = runner.get_inference_policy(device=wrapped.device)
        from isaaclab_newton.physics import NewtonManager
        solver = NewtonManager._solver
        m, d = solver.mj_model, solver.mjw_data
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "" for i in range(m.ngeom)]
        kind = np.array([0 if "/object" in nm else 1 if re.search(r"_pad(_\d+)?$", nm) else 2 if "/Robot/" in nm else 3 for nm in names])
        gbody = np.asarray(m.geom_bodyid); root = np.asarray(m.body_rootid)
        obj_body = int(gbody[np.flatnonzero(kind == 0)[0]])
        env.reset(seed=args.eval_seed)
        obs = wrapped.get_observations()
        n = u.num_envs; steps = int(wrapped.max_episode_length) - 1
        g = walk_goal(u)
        alive = np.ones(n, bool)
        cols = ("pad_active", "rigid_active", "fn_total", "pen_pad_mm", "pen_rigid_mm", "slip_max_mm_s", "spin_rad_s", "alive")
        rec = np.zeros((steps, n, len(cols)), np.float32)
        for t in range(steps):
            obs, _, dones, _ = wrapped.step(policy(obs))
            nc = int(d.nacon.numpy()[0])
            cvel = d.cvel.numpy(); com = d.subtree_com.numpy()
            row = np.zeros((n, len(cols)), np.float32)
            row[:, 6] = np.linalg.norm(cvel[:n, obj_body, :3], axis=1)
            if nc:
                geom = d.contact.geom.numpy()[:nc]; wid = d.contact.worldid.numpy()[:nc]
                pos = d.contact.pos.numpy()[:nc]; frame = d.contact.frame.numpy()[:nc].reshape(nc, 3, 3)
                dist = d.contact.dist.numpy()[:nc]
                adr = d.contact.efc_address.numpy()[:nc]; adr = adr[:, 0] if adr.ndim == 2 else adr
                f = d.efc.force.numpy(); f = f[0] if f.ndim == 2 else f
                fn = np.where(adr >= 0, f[np.clip(adr, 0, None)], 0.0)
                k0, k1 = kind[geom[:, 0]], kind[geom[:, 1]]
                on_obj = (k0 == 0) | (k1 == 0)
                other = np.where(k0 == 0, geom[:, 1], geom[:, 0]); ok = kind[other]
                act = on_obj & (fn > 1e-4) & (wid < n)
                for c in np.flatnonzero(on_obj & (wid < n)):
                    w = wid[c]; pen = max(0.0, -dist[c]) * 1e3
                    if ok[c] == 1:
                        row[w, 3] = max(row[w, 3], pen)
                    elif ok[c] == 2:
                        row[w, 4] = max(row[w, 4], pen)
                    if not act[c]:
                        continue
                    row[w, 2] += fn[c]
                    if ok[c] == 1:
                        row[w, 0] += 1
                        b = gbody[other[c]]
                        def vel(body):
                            v = cvel[w, body]; return v[3:] + np.cross(v[:3], pos[c] - com[w, root[body]])
                        rel = vel(obj_body) - vel(b)
                        tang = rel - frame[c, 0] * (rel @ frame[c, 0])
                        row[w, 5] = max(row[w, 5], float(np.linalg.norm(tang)) * 1e3)
                    elif ok[c] == 2:
                        row[w, 1] += 1
            ended = dones.bool().cpu().numpy() & alive
            row[:, 7] = alive & ~ended
            rec[t] = row
            alive &= ~ended
        live = rec[..., 7] > 0
        def dist_of(i):
            v = rec[..., i][live]; return {"median": float(np.median(v)), "p90": float(np.percentile(v, 90)), "p99": float(np.percentile(v, 99)), "max": float(v.max())}
        touching = live & (rec[..., 0] > 0)
        slip = rec[..., 5][touching]
        cnt = rec[..., 0] + rec[..., 1]
        changes = (np.abs(np.diff(cnt, axis=0)) > 0) & live[1:] & live[:-1]
        dt_ctrl = float(cfg.sim.dt * cfg.decimation)
        out = {"task": args.task, "checkpoint": "scripted" if args.scripted else str(args.checkpoint), "num_envs": n, "eval_seed": args.eval_seed, "steps": steps,
               "multiccd": os.environ.get("CODE_MULTICCD", "0") == "1", "control_dt_s": dt_ctrl,
               "walked_mm_mean": float(1e3 * g.walked.mean()), "in_play_share": float(live.mean()),
               "pad_active": dist_of(0), "rigid_active_step_share": float((rec[..., 1][live] > 0).mean()),
               "normal_force_N": dist_of(2), "pen_pad_mm": dist_of(3), "pen_rigid_mm": dist_of(4), "spin_rad_s": dist_of(6),
               "slip_mm_s_when_touching": {"median": float(np.median(slip)), "p90": float(np.percentile(slip, 90)), "p99": float(np.percentile(slip, 99)),
                                           "share_over_5": float((slip > 5).mean()), "share_over_20": float((slip > 20).mean())},
               "contact_count_changes_per_s": float(changes.sum() / max(1, (live[1:] & live[:-1]).sum()) / dt_ctrl),
               "note": "contacts read after each control step (every decimation x substeps physics steps), not every physics step"}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(out, indent=1))
        np.savez_compressed(args.output.with_suffix(".npz"), rec=rec, cols=np.array(cols))
        print("CONTACT_USAGE", json.dumps(out), flush=True)
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
