# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch, Phase I: a penetration audit of the trained finger-walk policies in their own simulator (Isaac Lab,
Newton MuJoCo-Warp), with a checker that does not use the simulator's contacts (report/SiT/penetration_spec.md).

Each environment runs one deterministic 10 s episode (eval_walk.py's protocol). After every control step the posed
collision geometry of the hand (every collision shape of the articulation: boxes, convex meshes, capsules, spheres,
sampled on their surfaces every STEP_M) is tested against the cylinder's analytic signed distance; a hand point inside
the cylinder by d means the two bodies overlap by at least d. Per step and environment the deepest overlap is kept with
the shape it came from and where on the shape (its local point), so the overlap can be classified (pad within its
deformation allowance, past it, a rigid link) and mapped on the finger.

    uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task CoDe-Finger-Walk-O-Eval \\
        --checkpoint <model.pt> --num_envs 64 --output logs/stay_in_touch/audit_walk_O_s20.npz physics=newton_mjwarp
    uv run python scripts/stay_in_touch/audit_walk.py --selftest      # the checker on known overlaps
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

STEP_M = 0.0005


def cylinder_sdf(p: np.ndarray, centre: np.ndarray, R: np.ndarray, radius: float, half_len: float,
                 axis: int = 2) -> np.ndarray:
    """Signed distance of world points p (N, 3) to a solid cylinder (its axis R's column ``axis``), negative inside."""
    q = (p - centre) @ R  # into the cylinder frame
    radial = [i for i in range(3) if i != axis]
    dr = np.linalg.norm(q[:, radial], axis=1) - radius
    dz = np.abs(q[:, axis]) - half_len
    outside = np.linalg.norm(np.stack([np.maximum(dr, 0), np.maximum(dz, 0)], 1), axis=1)
    return outside + np.minimum(np.maximum(dr, dz), 0.0)


def shape_points(kind: str, scale, src=None, step: float = STEP_M) -> np.ndarray:
    """Surface points of one collision shape in its own frame."""
    if kind in ("MESH", "CONVEX_MESH"):
        v, f = np.asarray(src.vertices) * scale, np.asarray(src.indices).reshape(-1, 3)
        pts = [v]
        a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
        size = np.maximum(np.linalg.norm(b - a, axis=1), np.linalg.norm(c - a, axis=1))
        nn = np.clip((size / step).astype(int), 1, 80)
        for n in sorted(set(nn)):
            sel = nn == n
            for i in range(n + 1):
                for j in range(n + 1 - i):
                    pts.append(a[sel] + i / n * (b[sel] - a[sel]) + j / n * (c[sel] - a[sel]))
        return np.concatenate(pts)
    if kind == "BOX":
        h = np.asarray(scale[:3])
        n = np.maximum((2 * h / step).astype(int), 2)
        g = [np.linspace(-h[i], h[i], n[i]) for i in range(3)]
        out = []
        for ax in range(3):
            o = [x for x in range(3) if x != ax]
            U, W = np.meshgrid(g[o[0]], g[o[1]])
            for s in (-1, 1):
                P = np.zeros((U.size, 3))
                P[:, o[0]], P[:, o[1]], P[:, ax] = U.ravel(), W.ravel(), s * h[ax]
                out.append(P)
        return np.concatenate(out)
    if kind in ("CAPSULE", "SPHERE", "CYLINDER"):
        r = scale[0]
        hh = scale[1] if kind != "SPHERE" else 0.0
        nt = max(int(2 * np.pi * r / step), 12)
        nz = max(int((2 * hh + 2 * r) / step), 4)
        th, z = np.meshgrid(np.linspace(0, 2 * np.pi, nt, endpoint=False), np.linspace(-hh - r, hh + r, nz))
        if kind == "CYLINDER":
            z = np.clip(z, -hh, hh)
            rad = np.full_like(z, r)
        else:
            rad = np.where(np.abs(z) > hh, np.sqrt(np.maximum(r ** 2 - (np.abs(z) - hh) ** 2, 0)), r)
        return np.stack([rad.ravel() * np.cos(th.ravel()), rad.ravel() * np.sin(th.ravel()), z.ravel()], 1)
    return np.zeros((0, 3))


def quat_xyzw_to_R(q) -> np.ndarray:
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(np.asarray(q)).as_matrix()


def selftest() -> int:
    """Known overlaps: a 3 mm-thick box under a 10 mm cylinder (axis along y) at known depths, and a box corner into the
    cylinder's side; the checker must return the geometric overlap to within the sampling step."""
    R = quat_xyzw_to_R([np.sqrt(0.5), 0, 0, np.sqrt(0.5)])  # z -> -y: the cylinder's axis along y
    box = shape_points("BOX", [0.015, 0.01, 0.0015])  # top face at z = +1.5 mm (box centred at the origin)
    ok = True
    for depth in (0.0, -0.0002, 0.0003, 0.001, 0.004):  # cylinder bottom at top face - depth
        c = np.array([0.0, 0.0, 0.0015 + 0.010 - depth])
        d = -cylinder_sdf(box, c, R, 0.010, 0.02).min()
        good = abs(max(d, 0) - max(depth, 0)) < STEP_M ** 2 / 0.010 + 1e-6 if depth > 0 else d <= 1e-9
        ok &= good
        print(f"face overlap {1e3 * depth:5.2f} mm -> checker {1e3 * max(d, 0):6.3f} mm {'ok' if good else 'FAIL'}")
    for depth in (0.0005, 0.002):  # the box's edge (x = 15 mm, z = 1.5 mm) pushed into the cylinder along the diagonal
        n = np.array([1.0, 0.0, 1.0]) / np.sqrt(2)
        c = np.array([0.015, 0.0, 0.0015]) + n * (0.010 - depth)
        d = -cylinder_sdf(box, c, R, 0.010, 0.02).min()
        good = abs(d - depth) < 2e-5
        ok &= good
        print(f"edge overlap {1e3 * depth:5.2f} mm -> checker {1e3 * d:6.3f} mm {'ok' if good else 'FAIL'}")
    print("selftest", "passed" if ok else "FAILED")
    return 0 if ok else 1


def _save(path, obj_arr, raw_q, sbody, hand_shapes, stf, types, scales, copies, n, local, depth, which, where,
          alive_log, walked, labels, radius, length, args, newton):
    np.savez_compressed(path, body_q=np.array(raw_q), obj_pose=obj_arr,
                        shape_body=sbody[hand_shapes], shape_tf=stf[hand_shapes],
                        shape_type=np.array([newton.GeoType(int(types[k])).name for k in hand_shapes]),
                        shape_scale=scales[hand_shapes],
                        env_shape_body=np.array([[sbody[copies[k][e]] for k in hand_shapes] for e in range(n)]),
                        local_points=np.array([local[k] for k in hand_shapes], dtype=object), depth=depth, which=which,
                        where=where, alive=alive_log, walked=walked,
                        shape_labels=np.array([labels[k] for k in hand_shapes] if hand_shapes else []),
                        shape_index=np.array(hand_shapes), radius=radius, length=length, bar=args.shape in ("box", "diamond"), capsule=args.shape == "capsule",
                        meta=json.dumps({"task": args.task, "checkpoint": str(args.checkpoint), "num_envs": n,
                                         "eval_seed": args.eval_seed, "step_m": STEP_M}))


def main() -> int:
    if "--selftest" in sys.argv:
        return selftest()
    from isaaclab.app import add_launcher_args, launch_simulation

    from isaaclab_tasks.utils import resolve_task_config, setup_preset_cli

    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--task", required=True)
    p.add_argument("--checkpoint", type=Path, default=None)
    p.add_argument("--scripted", action="store_true", help="run scripted_walk.py's controller in place of a policy")
    p.add_argument("--set", nargs="*", default=[], help="scripted controller parameters, name=value")
    p.add_argument("--shape", default=None, choices=("box", "diamond", "capsule"), help="a square bar of side 2 x radius in place of the cylinder (diamond: started on an edge)")
    p.add_argument("--start_mm", type=float, nargs=2, default=None, help="the object's start range along the face (default: the task's, on the proximal pad)")
    p.add_argument("--tilt_deg", type=float, default=0.0, help="gravity pitched tips-down (+) or tips-up (-) about the face's y")
    p.add_argument("--radius_mm", type=float, default=None, help="the object's radius (default: the task's)")
    p.add_argument("--targets_mm", nargs="+", type=float, default=None,
                   help="with --scripted: the walk's alternating targets, face x [mm] (default: the task's)")
    p.add_argument("--num_envs", type=int, default=64)
    p.add_argument("--eval_seed", type=int, default=94000)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--list_shapes", action="store_true")
    p.add_argument("--contacts", action="store_true", help="also record MJWarp's own contacts (dist, force, pair)")
    p.add_argument("--why", action="store_true", help="print which termination terms fire in the first steps")
    p.add_argument("--online", action="store_true", help="check inside the rollout (slow); default: save raw states")
    p.add_argument("--objects", nargs="+", default=["object"],
                   help="scene objects to record (e.g. object_a object_b for the Baoding task): one raw file each, "
                        "<output>_<name>.npz, when more than one")
    add_launcher_args(p)
    p.set_defaults(device=None, visualizer=[])
    args, hydra = setup_preset_cli(p, None)
    sys.argv = [sys.argv[0]] + hydra

    import gymnasium as gym
    import newton
    import torch

    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg
    from importlib.metadata import version

    if args.start_mm:
        import os
        os.environ["CODE_WALK_START_MM"] = ",".join(str(v) for v in args.start_mm)
    if args.shape:
        import os
        os.environ["CODE_WALK_SHAPE"] = args.shape
    if args.tilt_deg:
        import os
        os.environ["CODE_WALK_TILT_DEG"] = str(args.tilt_deg)
    if args.radius_mm:
        import os
        os.environ["CODE_WALK_RADIUS_MM"] = str(args.radius_mm)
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
            from scripted_walk import ScriptedWalk
            env.reset(seed=args.eval_seed)
            policy = ScriptedWalk(u, **{k: float(v) for k, v in (kv.split("=") for kv in args.set)})
            if args.targets_mm:
                goal = walk_goal(u)
                goal.targets = torch.tensor(args.targets_mm, device=u.device) * 1e-3
                goal.reset()
        else:
            runner = create_rsl_rl_runner(wrapped, agent)
            runner.load(str(args.checkpoint), load_cfg={"actor": True}, map_location=wrapped.device)
            policy = runner.get_inference_policy(device=wrapped.device)
            env.reset(seed=args.eval_seed)
        obs = wrapped.get_observations()
        model = u.sim.physics_manager.get_model()
        types, scales = model.shape_type.numpy(), model.shape_scale.numpy()
        sbody, stf = model.shape_body.numpy(), model.shape_transform.numpy()
        labels = list(model.shape_label)
        n = u.num_envs
        objs = [u.scene[k] for k in args.objects]
        obj = objs[0]
        size = getattr(obj.cfg.spawn, "size", None)  # a square bar (side, length, side): the in-run depth below uses
        # its inscribed cylinder; audit_check.py uses the bar itself
        if size is not None:
            radius, length = float(size[0]) / 2, float(size[1])
        else:
            radius, length = float(obj.cfg.spawn.radius), float(getattr(obj.cfg.spawn, "height", 0.0) or 0.0)  # 0: a ball
        # the collision shapes of env 0's hand (every env is a copy: their shapes repeat with an offset in body index)
        hand_shapes = [k for k, lab in enumerate(labels)
                       if lab.startswith("/World/envs/env_0/Robot") and "/visual" not in lab and sbody[k] >= 0]
        if args.list_shapes:
            grp = model.shape_collision_group.numpy() if hasattr(model, "shape_collision_group") else None
            flags = model.shape_flags.numpy() if hasattr(model, "shape_flags") else None
            objs = [k for k, lab in enumerate(labels) if lab.startswith("/World/envs/env_0/") and "Robot" not in lab]
            for k in hand_shapes + objs:
                print(k, labels[k], newton.GeoType(int(types[k])).name, np.round(scales[k], 4),
                      "group", None if grp is None else grp[k], "flags", None if flags is None else flags[k])
            try:
                from isaaclab_newton.physics import NewtonManager
                m = NewtonManager._solver.mj_model
                import mujoco
                print("mj geoms", m.ngeom)
                for b in range(m.nbody):  # the regularizer's approximate inverse mass per body (mj_setConst)
                    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ""
                    if b < 40:
                        print("  body", b, nm, "mass", round(float(m.body_mass[b]), 5), "invweight0",
                              np.round(m.body_invweight0[b], 3))
                for g in range(m.ngeom):
                    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
                    if g < 40:
                        print("  mj", g, nm, "contype", m.geom_contype[g], "conaff", m.geom_conaffinity[g],
                              "solref", m.geom_solref[g], "solimp", m.geom_solimp[g][:3], "margin", m.geom_margin[g])
            except Exception as ex:  # noqa: BLE001
                print("mj model not reachable:", ex)
            fp = getattr(model, "shape_collision_filter_pairs", None)
            print("filter pairs:", None if fp is None else len(fp))
            return 0
        local = {k: shape_points(newton.GeoType(int(types[k])).name, scales[k], model.shape_source[k]) for k in hand_shapes}
        # env e's copy of shape k: the same label with env_e
        index = {lab: k for k, lab in enumerate(labels)}
        copies = {k: [index[labels[k].replace("env_0", f"env_{e}", 1)] for e in range(n)] for k in hand_shapes}
        try:
            g = walk_goal(u)
        except Exception:  # noqa: BLE001  (tasks without the walk's goal term, e.g. Baoding)
            g = None
        steps = int(wrapped.max_episode_length) - 1
        depth = np.zeros((steps, n), np.float32)
        which = np.full((steps, n), -1, np.int32)
        where = np.zeros((steps, n, 3), np.float32)
        alive_log = np.zeros((steps, n), bool)
        walked = np.zeros((steps, n), np.float32)
        alive = np.ones(n, bool)
        raw_q, raw_obj = [], []
        raw_more = {}
        contacts_log = []
        for t in range(steps):
            obs, _, dones, _ = wrapped.step(policy(obs))
            if args.why and t < 3:
                tm = wrapped.unwrapped.termination_manager
                print("terminations step", t, {k: int(tm.get_term(k).sum()) for k in tm.active_terms})
            body_q = u.sim.physics_manager.get_state_0().body_q.numpy()
            pos = obj.data.root_pos_w.torch.cpu().numpy() if hasattr(obj.data.root_pos_w, "torch") \
                else obj.data.root_pos_w.cpu().numpy()
            quat = obj.data.root_quat_w.torch.cpu().numpy() if hasattr(obj.data.root_quat_w, "torch") \
                else obj.data.root_quat_w.cpu().numpy()
            raw_q.append(body_q.astype(np.float32))
            raw_obj.append(np.concatenate([pos, quat[:, [1, 2, 3, 0]]], 1).astype(np.float32))  # wxyz -> xyzw
            for k_, o_ in enumerate(objs[1:], start=1):
                p_ = o_.data.root_pos_w.torch.cpu().numpy() if hasattr(o_.data.root_pos_w, "torch") else o_.data.root_pos_w.cpu().numpy()
                q_ = o_.data.root_quat_w.torch.cpu().numpy() if hasattr(o_.data.root_quat_w, "torch") else o_.data.root_quat_w.cpu().numpy()
                raw_more.setdefault(k_, []).append(np.concatenate([p_, q_[:, [1, 2, 3, 0]]], 1).astype(np.float32))
            if args.contacts:
                from isaaclab_newton.physics import NewtonManager
                sd_ = NewtonManager._solver.mjw_data
                if t == 0:
                    print("solver geom/shape attrs:", [f for f in dir(NewtonManager._solver) if "geom" in f or "shape" in f])
                    print("mjw_data contact fields:", [f for f in dir(sd_.contact) if not f.startswith("_")])
                    print("mjw_data efc fields:", [f for f in dir(sd_.efc) if not f.startswith("_")])
                    print("nacon", sd_.nacon.numpy(), "naconmax", getattr(sd_, "naconmax", None),
                          "njmax", getattr(sd_, "njmax", None), "nefc shape", sd_.nefc.numpy().shape)
                nac = int(sd_.nacon.numpy()[0])
                c = sd_.contact
                rec = {"dist": c.dist.numpy()[:nac].copy(), "geom": c.geom.numpy()[:nac].copy(),
                       "world": c.worldid.numpy()[:nac].copy(), "efc": c.efc_address.numpy()[:nac].copy(),
                       "nefc": sd_.nefc.numpy().copy()}
                ef = sd_.efc.force.numpy()
                adr = rec["efc"][:, 0] if rec["efc"].ndim == 2 else rec["efc"]
                rec["fn"] = np.array([ef[w, a] if ef.ndim == 2 else ef[a] for w, a in zip(rec["world"], adr)]
                                     if nac else [], np.float32)
                if t == 0:  # which hand shape each solver geom is (per world), and the shapes' labels
                    rec["geom_to_shape"] = NewtonManager._solver.mjc_geom_to_newton_shape.numpy().copy()
                    rec["labels"] = [str(s_) for s_ in labels]
                contacts_log.append(rec)
            if not args.online:
                ended = dones.bool().cpu().numpy() & alive
                alive_log[t] = alive
                walked[t] = g.walked.cpu().numpy() if g is not None else 0.0
                alive &= ~ended
                continue
            for e in range(n):
                Rc = quat_xyzw_to_R(quat[e, [1, 2, 3, 0]])  # Isaac Lab's root_quat_w is wxyz
                best, bk, bp = 0.0, -1, np.zeros(3)
                for k in hand_shapes:
                    kk = copies[k][e]
                    bq = body_q[sbody[kk]]
                    Rb, pb = quat_xyzw_to_R(bq[3:]), bq[:3]
                    tf = stf[kk]
                    Rs, ps = quat_xyzw_to_R(tf[3:]), tf[:3]
                    P = (local[k] @ Rs.T + ps) @ Rb.T + pb
                    if np.linalg.norm(P.mean(0) - pos[e]) > radius + length:
                        continue
                    sd = cylinder_sdf(P, pos[e], Rc, radius, length / 2, axis=1)  # spawned with axis "Y"
                    i = int(np.argmin(sd))
                    if -sd[i] > best:
                        best, bk, bp = float(-sd[i]), k, local[k][i]
                depth[t, e], which[t, e], where[t, e] = best, bk, bp
            ended = dones.bool().cpu().numpy() & alive
            alive_log[t] = alive
            walked[t] = g.walked.cpu().numpy() if g is not None else 0.0
            alive &= ~ended
        if args.scripted:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            np.save(args.output.with_suffix(".ctrl.npy"), np.array(policy.log))
        env.close()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    outputs = [(args.output, np.array(raw_obj))]
    if len(args.objects) > 1:  # one raw file per object, the same hand states (audit_check.py reads one object)
        outputs = [(args.output.with_name(f"{args.output.stem}_{name}.npz"),
                    np.array(raw_obj) if k == 0 else np.array(raw_more[k])) for k, name in enumerate(args.objects)]
    for out_path, obj_arr in outputs:
        _save(out_path, obj_arr, raw_q, sbody, hand_shapes, stf, types, scales, copies, n, local, depth, which, where,
              alive_log, walked, labels, radius, length, args, newton)
    if args.contacts:
        import pickle
        with open(args.output.with_suffix(".contacts.pkl"), "wb") as fh:
            pickle.dump(contacts_log, fh)
    print("wrote", ", ".join(str(o) for o, _ in outputs))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
