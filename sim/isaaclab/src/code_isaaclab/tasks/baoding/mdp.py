# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Terms of the Baoding task (:mod:`.env_cfg`): the reset (hand pose and the two balls on the palm), the pair's turn
about the palm normal, observations, rewards and terminations.

The palm frame has the environment's axes (palm up: x toward the fingertips, z the palm normal, up) and its origin at
the palm shell's face centre (``env.cfg.palm_origin``); counter-clockwise seen from above the palm is +yaw about z."""

from __future__ import annotations

import math

import torch

from isaaclab.managers import ManagerTermBase, SceneEntityCfg

from code_isaaclab.flexion_control import FlexionTables
from code_isaaclab.loops import FourBarTables

from ..finger_relay.mdp import _finite, action_rate_l2  # noqa: F401
from ..rotate_cube.rotate_cube_mdp import _t, actuated_targets_normalized  # noqa: F401
from ..rotate_cube.rotate_cube_mdp import servo_torque_l2 as _servo_torque_l2
from ..rotate_cube_omnireset.mdp import recover_worlds

BALLS = ("ball_a", "ball_b")


def _origin(env) -> torch.Tensor:
    cache = getattr(env, "_baoding_palm_origin", None)
    if cache is None:
        cache = torch.tensor(env.cfg.palm_origin, device=env.device, dtype=torch.float32)
        env._baoding_palm_origin = cache
    return cache


def ball_pos(env, name: str) -> torch.Tensor:
    """A ball's centre in the palm frame [m], ``(num_envs, 3)``."""
    return _finite(_t(env.scene[name].data.root_pos_w) - env.scene.env_origins - _origin(env))


def pair_angle(env) -> torch.Tensor:
    """Yaw of the vector from ball a to ball b about the palm normal [rad]."""
    d = ball_pos(env, "ball_b") - ball_pos(env, "ball_a")
    return torch.atan2(d[:, 1], d[:, 0])


# --- reset --------------------------------------------------------------------------------------------------------


class BaodingReset(ManagerTermBase):
    """Reset event (registered as ``reset_grasp``, the name :class:`~..rotate_cube.rotate_cube_mdp.RelativeFlexionAction`
    reads its start targets from): the hand at its default pose with U(+-``joint_noise``) rad on every actuated joint
    (PIP in flexion, the four-bar closed from the tables), the two balls ``separation_m`` apart about the palm centre
    shifted by U(+-``center_jitter_m``) in x and y, the pair turned by a uniform yaw, their centres ``z_m`` above the
    palm face, at rest. ``grasp_target``: the actuated targets at reset (PIP in flexion)."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        p = cfg.params
        self.robot = env.scene["robot"]
        self._actuated = [self.robot.joint_names.index(j) for j in p["actuated"]]
        self._names = list(p["actuated"])
        self.grasp_target = torch.zeros(env.num_envs, len(self._actuated), device=env.device)
        self._four_bar = FourBarTables(p["four_bar_tables"], self.robot.joint_names, device=env.device)
        self._flex = FlexionTables(p["four_bar_tables"], device=env.device)

    def _to_flexion(self, q_act: torch.Tensor) -> torch.Tensor:
        out = q_act.clone()
        for k, name in enumerate(self._names):
            if name.endswith("_pip_servo"):
                out[:, k] = self._flex.flexion(name, q_act[:, k])
        return out

    def __call__(self, env, env_ids, actuated: list, four_bar_tables: dict, joint_noise: float, separation_m: float,
                 center_jitter_m: float, z_m: float):
        if env_ids is None or isinstance(env_ids, slice):
            ids = torch.arange(env.num_envs, device=env.device)
        else:
            ids = torch.as_tensor(env_ids, device=env.device, dtype=torch.long)
        k, dev = len(ids), env.device
        if hasattr(env, "termination_manager") and "non_finite" in env.termination_manager.active_terms:
            bad = env.termination_manager.get_term_cfg("non_finite").func.last_bad[ids]
            if bad.any():
                recover_worlds(env, ids[bad])
        q = _t(self.robot.data.default_joint_pos)[ids].clone()
        noise = (2.0 * torch.rand(k, len(self._actuated), device=dev) - 1.0) * joint_noise
        lo, hi = (_t(self.robot.data.soft_joint_pos_limits)[ids][:, self._actuated, i] for i in (0, 1))
        for c, j in enumerate(self._actuated):
            name = self._names[c]
            if name.endswith("_pip_servo"):  # perturb the flexion, then close the four-bar
                flex = (self._flex.flexion(name, q[:, j]) + noise[:, c]).clamp(0.0, 2.094)
                q[:, j] = self._flex.servo(name, flex)
            else:
                q[:, j] = torch.minimum(torch.maximum(q[:, j] + noise[:, c], lo[:, c]), hi[:, c])
        q = self._four_bar.close_from_servo(q)
        self.robot.write_joint_position_to_sim_index(position=q, env_ids=ids)
        self.robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q), env_ids=ids)
        self.robot.set_joint_position_target_index(target=q, env_ids=ids)
        self.grasp_target[ids] = self._to_flexion(q[:, self._actuated])

        centre = torch.zeros(k, 3, device=dev)
        centre[:, :2] = (2.0 * torch.rand(k, 2, device=dev) - 1.0) * center_jitter_m
        centre[:, 2] = z_m
        yaw = (2.0 * torch.rand(k, device=dev) - 1.0) * math.pi
        half = 0.5 * separation_m * torch.stack((torch.cos(yaw), torch.sin(yaw), torch.zeros_like(yaw)), dim=1)
        base = env.scene.env_origins[ids] + _origin(env)
        for name, sign in zip(BALLS, (-1.0, 1.0)):
            ball = env.scene[name]
            pos = base + centre + sign * half
            quat = _t(ball.data.default_root_pose)[ids, 3:7].clone()
            ball.write_root_pose_to_sim_index(root_pose=torch.cat((pos, quat), dim=1), env_ids=ids)
            ball.write_root_velocity_to_sim_index(root_velocity=torch.zeros(k, 6, device=dev), env_ids=ids)


# --- rewards ------------------------------------------------------------------------------------------------------


class PairRotation(ManagerTermBase):
    """The pair's turn (it runs first): ``omega``, the finite-difference yaw rate of the ball-a-to-ball-b vector about
    the palm normal [rad/s] (wrapped, 0 on an episode's first step), and ``turned``, its integral [rad]. Returns
    ``clip(omega, -clip, clip)``: counter-clockwise seen from above the palm is positive. Logs
    ``Metrics/turns_per_episode`` (net turns) at reset."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n, dev = env.num_envs, env.device
        self.prev = torch.zeros(n, device=dev)
        self.omega = torch.zeros(n, device=dev)
        self.turned = torch.zeros(n, device=dev)
        self.fresh = torch.ones(n, dtype=torch.bool, device=dev)
        self.steps = torch.zeros(n, dtype=torch.long, device=dev)

    def reset(self, env_ids=None):
        ids = slice(None) if env_ids is None else env_ids
        done = self.steps[ids] > 0
        if bool(done.any()):
            log = self._env.extras.setdefault("log", {})
            log["Metrics/turns_per_episode"] = float(self.turned[ids][done].mean() / (2 * math.pi))
        self.fresh[ids] = True
        self.omega[ids] = 0.0
        self.turned[ids] = 0.0
        self.steps[ids] = 0

    def __call__(self, env, clip: float) -> torch.Tensor:
        theta = pair_angle(env)
        d = torch.remainder(theta - self.prev + math.pi, 2 * math.pi) - math.pi
        d = torch.where(self.fresh, torch.zeros_like(d), d)
        self.prev[:] = theta
        self.fresh[:] = False
        self.omega[:] = d / env.step_dt
        self.turned += d
        self.steps += 1
        return self.omega.clamp(-clip, clip)


def pair_rotation(env) -> PairRotation:
    return env.reward_manager.get_term_cfg("rotation").func


def servo_torque_l2(env, tau_max: float, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """rotate_cube's torque penalty, 0 in a world whose state is non-finite (``NonFinite`` ends it on the same step;
    a NaN reward stops the runner)."""
    return _finite(_servo_torque_l2(env, tau_max, asset_cfg))


def ball_off_centre(env, free_radius_m: float) -> torch.Tensor:
    """Sum over the balls of their horizontal distance from the palm centre beyond ``free_radius_m`` [m]."""
    return sum((ball_pos(env, b)[:, :2].norm(dim=1) - free_radius_m).clamp_min(0.0) for b in BALLS)


def ball_lin_vel_z_l2(env) -> torch.Tensor:
    """Sum over the balls of their vertical speed squared: bouncing or tossing the balls (m^2/s^2)."""
    return sum(_finite(_t(env.scene[b].data.root_lin_vel_w))[:, 2].square() for b in BALLS)


# --- observations -------------------------------------------------------------------------------------------------


def balls_obs(env) -> torch.Tensor:
    """Both balls' palm-frame positions [dm] and linear velocities [m/s, clipped to +-2], and the pair's yaw as
    (sin, cos), ``(num_envs, 14)``."""
    parts = []
    for b in BALLS:
        parts.append(ball_pos(env, b) * 10.0)
    for b in BALLS:
        parts.append(_finite(_t(env.scene[b].data.root_lin_vel_w)).clamp(-2.0, 2.0))
    theta = pair_angle(env)
    parts.append(torch.stack((torch.sin(theta), torch.cos(theta)), dim=1))
    return torch.cat(parts, dim=1)


def balls_priv(env) -> torch.Tensor:
    """The critic's extras: both balls' angular velocities (rad/s over 20, clipped to +-1) and the pair's yaw rate
    (rad/s over 5), ``(num_envs, 7)``."""
    w = [(_finite(_t(env.scene[b].data.root_ang_vel_w)) / 20.0).clamp(-1.0, 1.0) for b in BALLS]
    if hasattr(env, "reward_manager"):
        omega = pair_rotation(env).omega
    else:
        omega = torch.zeros(env.num_envs, device=env.device)
    return torch.cat(w + [(omega / 5.0).clamp(-1.0, 1.0)[:, None]], dim=1)


# --- terminations -------------------------------------------------------------------------------------------------


def ball_lost(env, drop_m: float, radius_m: float) -> torch.Tensor:
    """A ball's centre more than ``drop_m`` below the palm face or more than ``radius_m`` from the palm centre
    (horizontally)."""
    out = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
    for b in BALLS:
        p = ball_pos(env, b)
        out |= (p[:, 2] < -drop_m) | (p[:, :2].norm(dim=1) > radius_m)
    return out


class NonFinite(ManagerTermBase):
    """Termination: a non-finite hand or ball state; the reset recovers flagged worlds (``recover_worlds``)."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.last_bad = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)

    def __call__(self, env) -> torch.Tensor:
        r = env.scene["robot"]
        states = [_t(r.data.joint_pos), _t(r.data.joint_vel)]
        for b in BALLS:
            o = env.scene[b]
            states += [_t(o.data.root_pose_w), _t(o.data.root_vel_w)]
        bad = ~torch.stack([torch.isfinite(x).all(dim=1) for x in states], dim=1).all(dim=1)
        self.last_bad = bad.clone()
        return bad


__all__ = [
    "BALLS",
    "BaodingReset",
    "NonFinite",
    "PairRotation",
    "action_rate_l2",
    "actuated_targets_normalized",
    "ball_lin_vel_z_l2",
    "ball_lost",
    "ball_off_centre",
    "ball_pos",
    "balls_obs",
    "balls_priv",
    "pair_angle",
    "servo_torque_l2",
]
