# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""SiT Study 2: dump the MuJoCo-Warp model the training environment hands to the solver, so a standalone scene can be
matched to it field by field: ``opt`` (timestep, solver, iterations, cone, impratio, ccd settings, enable/disable
flags) and, for the object and the pad/link geoms of env 0, type, size, margin, gap, condim, friction, solref,
solimp, priority, contype/conaffinity, and the bodies' mass and inertia.

    uv run python scripts/stay_in_touch/dump_mjw_model.py --task CoDe-Finger-Walk-V1CB-Eval --num_envs 2 \\
        --output logs/stay_in_touch/mjw_model_V1CB.json physics=newton_mjwarp
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def dump_model(m) -> dict:
    """Solver options and geom/body fields of a CPU ``mujoco.MjModel``."""
    import mujoco
    import numpy as np

    opt = {k: (np.asarray(getattr(m.opt, k)).tolist()) for k in dir(m.opt) if not k.startswith("_") and not callable(getattr(m.opt, k))}
    geoms = []
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        geoms.append({
            "id": g, "name": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "",
            "body": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "", "body_id": b,
            "type": mujoco.mjtGeom(int(m.geom_type[g])).name, "size": m.geom_size[g].tolist(),
            "margin": float(m.geom_margin[g]), "gap": float(m.geom_gap[g]), "condim": int(m.geom_condim[g]),
            "friction": m.geom_friction[g].tolist(), "solref": m.geom_solref[g].tolist(), "solimp": m.geom_solimp[g].tolist(),
            "solmix": float(m.geom_solmix[g]), "priority": int(m.geom_priority[g]),
            "contype": int(m.geom_contype[g]), "conaffinity": int(m.geom_conaffinity[g]),
            "dataid": int(m.geom_dataid[g]),
            "mesh_nvert": int(m.mesh_vertnum[m.geom_dataid[g]]) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_dataid[g] >= 0 else None,
            "body_mass": float(m.body_mass[b]), "body_inertia": m.body_inertia[b].tolist(),
        })
    meshes = {}
    for g in range(m.ngeom):  # the pad meshes' vertices in the geom frame, with the geom's pose in its body
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and "index_proximal_pad" in name:
            k = int(m.geom_dataid[g]); a0, n = int(m.mesh_vertadr[k]), int(m.mesh_vertnum[k])
            meshes[name] = {"vert": m.mesh_vert[a0:a0 + n].tolist(), "geom_pos": m.geom_pos[g].tolist(), "geom_quat": m.geom_quat[g].tolist()}
    return {"opt": opt, "ngeom": int(m.ngeom), "nbody": int(m.nbody), "geoms": geoms, "meshes": meshes,
            "nconmax_njmax_note": "buffer sizes are on the mjw data, not the CPU model"}


def main() -> None:
    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--num_envs", type=int, default=2)
    p.add_argument("--output", type=Path, required=True)
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import torch

    import code_isaaclab.tasks  # noqa: F401

    cfg, _ = resolve_task_config(args.task, "rsl_rl_cfg_entry_point")
    cfg.scene.num_envs = args.num_envs
    args.device = cfg.sim.device
    with launch_simulation(cfg, args), torch.inference_mode():
        env = gym.make(args.task, cfg=cfg)
        env.reset(seed=0)
        from isaaclab_newton.physics import NewtonManager
        solver = NewtonManager._solver
        out = dump_model(solver.mj_model)
        out["task"] = args.task
        out["use_mujoco_contacts"] = bool(getattr(solver, "use_mujoco_contacts", True))
        out["sim_dt"] = cfg.sim.dt
        out["decimation"] = cfg.decimation
        d = solver.mjw_data
        out["nconmax"] = int(getattr(d, "naconmax", getattr(d, "nconmax", -1)) if not hasattr(d, "nconmax") else d.nconmax)
        out["njmax"] = int(getattr(d, "njmax", -1))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(out, indent=1, default=str))
        print("DUMPED", args.output, out["ngeom"], "geoms")
        env.close()


if __name__ == "__main__":
    main()
