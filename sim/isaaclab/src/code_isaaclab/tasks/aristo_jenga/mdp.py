# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""MDP terms of the ARISTO Jenga tasks (``env_cfg``): pull the pinched centre block out of the tower (``pull``), or
push a pinched block back into the empty slot (``insert``).

Notation: ``target`` is the block in the hand, ``tower`` the collection of the other blocks. Every task measures the
target along the slot axis (world x): ``out_m`` = how far the target's centre lies outside its seated position
(``seat_x - x``), 0 when fully seated."""

from __future__ import annotations

import math

import torch

from isaaclab.managers import ManagerTermBase

from ..rotate_cube.rotate_cube_mdp import _t


# --- state helpers ----------------------------------------------------------------------------------------------


def target_pos(env) -> torch.Tensor:
    """The target block's centre relative to the environment origin (N, 3)."""
    return _t(env.scene["target"].data.root_link_pose_w)[:, :3] - env.scene.env_origins


def target_quat(env) -> torch.Tensor:
    """The target block's orientation, xyzw (N, 4)."""
    return _t(env.scene["target"].data.root_link_pose_w)[:, 3:7]


def tower_init(env) -> torch.Tensor:
    """Each tower block's initial centre relative to the environment origin (B, 3), in the collection's order."""
    if not hasattr(env, "_tower_init"):
        names = env.scene["tower"].body_names
        env._tower_init = torch.tensor([env.cfg.tower_init[n] for n in names], device=env.device)
    return env._tower_init


def tower_disp(env) -> torch.Tensor:
    """Each tower block's displacement from its initial pose (N, B, 3)."""
    now = _t(env.scene["tower"].data.body_link_pose_w)[..., :3] - env.scene.env_origins[:, None]
    return now - tower_init(env)[None]


def tilt(quat_xyzw: torch.Tensor) -> torch.Tensor:
    """The rotation angle (rad) from the block's initial (identity) orientation: 2 acos|w|."""
    return 2.0 * torch.acos(quat_xyzw[:, 3].abs().clamp(max=1.0))


def out_m(env) -> torch.Tensor:
    return env.cfg.seat_x - target_pos(env)[:, 0]


def touch_forces(env) -> torch.Tensor:
    """Per finger (index, middle, thumb) the contact force on the target, world frame (N, 3, 3). The sensor's own
    filter order is not the configured one, so the fingers are picked by name."""
    sen = env.scene.sensors["touch"]
    if not hasattr(env, "_touch_order"):
        names = list(sen.filter_object_names)
        env._touch_order = [names.index(f"{f}_distal") for f in ("index", "middle", "thumb")]
    return _t(sen.data.force_matrix_w).reshape(env.num_envs, -1, 3)[:, env._touch_order]


# --- observations -------------------------------------------------------------------------------------------------


def _ids(env, names) -> list[int]:
    cache = env.__dict__.setdefault("_aristo_ids", {})
    key = tuple(names)
    if key not in cache:
        cache[key] = [env.scene["robot"].joint_names.index(n) for n in names]
    return cache[key]


def joint_pos_rel(env, names) -> torch.Tensor:
    r = env.scene["robot"]
    return _finite((_t(r.data.joint_pos) - _t(r.data.default_joint_pos))[:, _ids(env, names)])


def joint_vel_scaled(env, names, scale: float) -> torch.Tensor:
    return _finite(_t(env.scene["robot"].data.joint_vel)[:, _ids(env, names)] * scale)


def touch_obs(env, max_force_n: float, noise: float) -> torch.Tensor:
    """Fingertip touch: each finger's contact force vector, clipped to ``max_force_n`` and normalised, with a uniform
    gain error of +-``noise`` (the hand stays near the world axes, so world and hand frames nearly agree)."""
    f = touch_forces(env)
    gain = 1.0 + noise * (2 * torch.rand(f.shape[:2] + (1,), device=f.device) - 1)
    return _finite((f * gain).clamp(-max_force_n, max_force_n).reshape(env.num_envs, -1) / max_force_n)


def target_priv(env) -> torch.Tensor:
    """Critic only: target position relative to its seated pose, orientation, linear velocity."""
    p = target_pos(env)
    seat = torch.tensor(env.cfg.seat_pos, device=env.device)
    v = _t(env.scene["target"].data.root_link_lin_vel_w) if hasattr(env.scene["target"].data, "root_link_lin_vel_w") \
        else _t(env.scene["target"].data.root_lin_vel_w)
    return _finite(torch.cat(((p - seat) * 20.0, target_quat(env), v), dim=1))


def tower_priv(env) -> torch.Tensor:
    """Critic only: every tower block's displacement (cm)."""
    return _finite(tower_disp(env).reshape(env.num_envs, -1) * 100.0)


def _finite(x: torch.Tensor) -> torch.Tensor:
    return torch.nan_to_num(x, nan=0.0, posinf=0.0, neginf=0.0)


# --- rewards ------------------------------------------------------------------------------------------------------


class Progress(ManagerTermBase):
    """Potential-based progress of ``out_m`` toward the goal: pull (increasing ``out_m`` up to ``goal_m``) or insert
    (decreasing it to 0). Reward per step = (phi_t - phi_{t-1}) / step_dt, phi in metres."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.prev = torch.zeros(env.num_envs, device=env.device)

    def reset(self, env_ids=None):
        if env_ids is None:
            env_ids = slice(None)
        self.prev[env_ids] = self._phi(self._env)[env_ids]

    def _phi(self, env):
        o = out_m(env)
        if env.cfg.mode == "pull":
            return o.clamp(0.0, env.cfg.goal_out_m)
        return -o.clamp(0.0, env.cfg.start_out_m + 0.01)

    def __call__(self, env):
        phi = self._phi(env)
        r = (phi - self.prev).clamp(-0.01, 0.01) / env.step_dt
        self.prev = phi.clone()
        return _finite(r)


def grasp_held(env, min_force_n: float) -> torch.Tensor:
    """1 while the index and the thumb both press on the target."""
    f = touch_forces(env).norm(dim=-1)
    return ((f[:, 0] > min_force_n) & (f[:, 2] > min_force_n)).float()


def tower_shift(env) -> torch.Tensor:
    """Each tower block's disturbance (N, B): its horizontal displacement, plus any vertical drop beyond 5 mm. The
    tower settles by up to 4 mm at the top under MuJoCo's soft contacts, which is not a disturbance."""
    d = tower_disp(env)
    return d[..., :2].norm(dim=-1) + (d[..., 2].abs() - 0.005).clamp(min=0.0)


def tower_disturbance(env, deadband_m: float) -> torch.Tensor:
    """Summed tower-block disturbance beyond ``deadband_m`` per block (metres; weight negative)."""
    return _finite((tower_shift(env) - deadband_m).clamp(min=0.0).sum(dim=1))


def target_tilt(env) -> torch.Tensor:
    return _finite(tilt(target_quat(env)))


def success(env) -> torch.Tensor:
    return _success(env).float()


def action_rate_l2(env) -> torch.Tensor:
    am = env.action_manager
    return _finite(((am.action - am.prev_action) ** 2).sum(dim=1))


# --- terminations ---------------------------------------------------------------------------------------------------


def _success(env) -> torch.Tensor:
    o = out_m(env)
    upright = tilt(target_quat(env)) < math.radians(15.0)
    if env.cfg.mode == "pull":
        return (o > env.cfg.goal_out_m) & upright
    return (o < env.cfg.goal_out_m) & upright


def succeeded(env) -> torch.Tensor:
    return _success(env)


def failed(env, tower_max_m: float, drop_m: float) -> torch.Tensor:
    """The tower disturbed (a block moved more than ``tower_max_m``), the target dropped below its seat height by
    ``drop_m``, or a non-finite state."""
    collapse = tower_shift(env).amax(dim=1) > tower_max_m
    drop = target_pos(env)[:, 2] < env.cfg.seat_pos[2] - drop_m
    r = env.scene["robot"]
    bad = ~(torch.isfinite(_t(r.data.joint_pos)).all(dim=1) & torch.isfinite(target_pos(env)).all(dim=1))
    log = env.extras.setdefault("log", {})
    for k, v in (("collapse", collapse), ("drop", drop), ("non_finite", bad)):
        log[f"Metrics/fail_{k}"] = float(v.float().mean())
    return collapse | drop | bad


# --- events ---------------------------------------------------------------------------------------------------------


def reset_scene(env, env_ids, open_pose: dict, hand_noise_m: float, start_out_m: float):
    """Tower blocks to their initial poses, the target ``start_out_m`` out of its slot, the hand at its default pose
    (+-``hand_noise_m`` per axis) with the fingers open (``open_pose``) around the target; the finger targets are the
    default (squeezed) pose, so a zero action closes the pinch."""
    if env_ids is None or isinstance(env_ids, slice):
        ids = torch.arange(env.num_envs, device=env.device)
    else:
        ids = torch.as_tensor(env_ids, device=env.device, dtype=torch.long)
    n = len(ids)
    origins = env.scene.env_origins[ids]
    tower = env.scene["tower"]
    pose = _t(tower.data.default_body_pose)[ids].clone()
    pose[..., :3] = tower_init(env)[None] + origins[:, None]
    tower.write_body_pose_to_sim_index(body_poses=pose, env_ids=ids)
    tower.write_body_velocity_to_sim_index(body_velocities=torch.zeros(n, pose.shape[1], 6, device=env.device),
                                           env_ids=ids)
    tgt = env.scene["target"]
    seat = torch.tensor(env.cfg.seat_pos, device=env.device)
    p = seat + torch.tensor([-start_out_m, 0.0, 0.0], device=env.device)
    q = torch.tensor([0.0, 0.0, 0.0, 1.0], device=env.device).expand(n, 4)
    tgt.write_root_pose_to_sim_index(root_pose=torch.cat((origins + p, q), dim=1), env_ids=ids)
    tgt.write_root_velocity_to_sim_index(root_velocity=torch.zeros(n, 6, device=env.device), env_ids=ids)
    robot = env.scene["robot"]
    jp = _t(robot.data.default_joint_pos)[ids].clone()
    for name, v in open_pose.items():
        jp[:, robot.joint_names.index(name)] = v
    for k in range(3):
        jp[:, robot.joint_names.index(("float_x", "float_y", "float_z")[k])] += hand_noise_m * (
            2 * torch.rand(n, device=env.device) - 1)
    robot.write_joint_position_to_sim_index(position=jp, env_ids=ids)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(jp), env_ids=ids)
    robot.set_joint_position_target_index(target=_t(robot.data.default_joint_pos)[ids].clone(), env_ids=ids)


# --- actions ----------------------------------------------------------------------------------------------------------

from isaaclab.envs.mdp.actions.actions_cfg import JointPositionActionCfg  # noqa: E402
from isaaclab.envs.mdp.actions.joint_actions import JointPositionAction  # noqa: E402
from isaaclab.utils import configclass  # noqa: E402


class EMAJointPositionAction(JointPositionAction):
    """Absolute joint targets (offset + scale x action) low-passed per policy step: target = alpha x new + (1 - alpha)
    x previous target, reset to the offset. Rapid target jitter of a pinching finger walks the block along its
    pads (a ratchet); the filter removes it."""

    cfg: "EMAJointPositionActionCfg"

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self._ema = None

    def process_actions(self, actions):
        super().process_actions(actions)
        new = self.processed_actions
        new = new if isinstance(new, torch.Tensor) else new.torch
        if self._ema is None:
            self._ema = self._offset_tensor().expand_as(new).clone()
        self._ema = self.cfg.alpha * new + (1.0 - self.cfg.alpha) * self._ema
        new.copy_(self._ema)

    def _offset_tensor(self) -> torch.Tensor:
        off = self._offset
        off = off if isinstance(off, torch.Tensor) else (off.torch if hasattr(off, "torch") else torch.as_tensor(off))
        return off.to(self.device) if off.dim() > 0 else off.to(self.device).expand(self.num_envs, self.action_dim)

    def reset(self, env_ids=None):
        super().reset(env_ids)
        if self._ema is not None:
            ids = slice(None) if env_ids is None else env_ids
            self._ema[ids] = self._offset_tensor().expand_as(self._ema)[ids]


@configclass
class EMAJointPositionActionCfg(JointPositionActionCfg):
    class_type: type = EMAJointPositionAction
    alpha: float = 0.2
