# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Stay in Touch: a finger-walk controller without learning, the same law on every hand: feedback from the
cylinder's position to the PIP flexion. ``audit_walk.py --scripted`` runs it in place of a policy.

The pads are domed (1 mm), so a cylinder on the joint-side half of the proximal pads rolls toward the PIP joint and
comes to rest against the distal pads: it sits in the wedge between the two pad faces, tangent to both, at a place
``x_w(q)`` that moves toward the MCP as the flexion ``q`` grows. That makes the flexion a position actuator for the
cylinder, and the controller is an integrator on the target error ``e = x* - x`` with a proportional term:

    q_i <- clip(q_i - ki e dt, 0, q_max),   q = q_i - kp e        (one command for the three PIPs)

``e > 0`` (the cylinder has to go toward the tips) opens the wedge and the cylinder follows it down the dome;
``e < 0`` closes the wedge and pushes it back up. The rate of ``q_i`` is limited to ``rate_deg_s`` so the motion
stays quasi-static. Nothing in it is specific to a hand: it needs the cylinder's x and the target.

``cycle=1`` replaces it by a grasp cycle, the same on every hand and with no target: every finger flexes at
``close_deg_s`` until its own distal touch force passes ``press_n`` (touch ends the closing, so the three pads load
the object whatever the hand's shape), the grasp is held ``hold_s``, the fingers open to ``open_to_deg`` (0) at
``open_deg_s`` and wait ``rest_s``. The object is enclosed by the proximal and distal pads and released again, a few times per episode;
what is read from it is the contacts, not a success. ``sync=1`` moves the three fingers as one (the first
touch ends the closing for all): with an object lying across them it is one finger's section, three times.

``sweep=1`` replaces the feedback by a slow ramp (close to ``sweep_hi_deg``, then open to 0 at ``sweep_deg_s``): the
cylinder's place and height along the wedge's whole travel, across the PIP joint.
"""

from __future__ import annotations

import math

import torch

Q_MAX = math.radians(120.0)
DEFAULTS = {"ki_deg_mm_s": 6.0, "kp_deg_mm": 1.0, "rate_deg_s": 40.0, "sweep": 0.0, "sweep_hi_deg": 50.0,
            "sweep_deg_s": 6.0, "close_deg_s": 30.0, "cycle": 0.0, "press_n": 1.0, "hold_s": 0.5, "open_deg_s": 60.0, "rest_s": 0.3,
            "close_max_s": 3.0, "open_to_deg": 0.0, "sync": 0.0}


def _t(x):
    return x.torch if hasattr(x, "torch") else x


class ScriptedWalk:
    def __init__(self, env, **overrides):
        from code_isaaclab.tasks.finger_walk.mdp import walk_goal

        unknown = set(overrides) - set(DEFAULTS)
        if unknown:
            raise ValueError(f"unknown controller parameters: {sorted(unknown)}")
        self.env, self.goal = env, walk_goal(env)
        self.p = {**DEFAULTS, **overrides}
        self._term = env.action_manager.get_term("joint_pos")  # the three PIPs, commanded in flexion
        n, dev = env.num_envs, env.device
        self.q_i = torch.zeros(n, device=dev)
        self.opening = torch.zeros(n, dtype=torch.bool, device=dev)
        self.q3 = torch.zeros(n, 3, device=dev)  # the grasp cycle's command per finger
        self.phase = torch.zeros(n, dtype=torch.long, device=dev)  # 0 close, 1 hold, 2 open, 3 rest
        self.clock = torch.zeros(n, device=dev)
        self.log: list = []

    def flexion(self) -> torch.Tensor:
        """Measured PIP flexion [rad], ``(num_envs, 3)``."""
        t = self._term
        theta = _t(t._asset.data.joint_pos)[:, t._pip_joint_ids]
        return torch.stack([t._tables.flexion(n, theta[:, i]) for i, (_, n) in enumerate(t._pip)], dim=1)

    def force(self) -> torch.Tensor:
        """Touch force of each finger's distal pad on the cylinder [N], ``(num_envs, 3)``."""
        f = _t(self.env.scene.sensors["tip_touch"].data.force_matrix_w)
        return torch.nan_to_num(f.reshape(self.env.num_envs, -1, 3).norm(dim=-1))

    def __call__(self, obs=None) -> torch.Tensor:
        env, p, g = self.env, self.p, self.goal
        dt, rad = env.step_dt, math.radians
        q_meas = self.flexion()
        fresh = env.episode_length_buf == 0
        self.q_i = torch.where(fresh, q_meas.mean(dim=1), self.q_i)
        e = g.target() - g.x
        if p["cycle"]:
            f = self.force()
            if p["sync"]:  # one finger section: the three fingers move as one, on the largest touch force
                f = f.max(dim=1, keepdim=True).values.expand(-1, 3)
            self.q3 = torch.where(fresh[:, None], q_meas, self.q3)
            self.phase[fresh] = 0
            self.clock = torch.where(fresh, torch.zeros_like(self.clock), self.clock + dt)
            closing, opening = (self.phase == 0)[:, None], (self.phase == 2)[:, None]
            self.q3 = torch.where(closing & (f < p["press_n"]), self.q3 + rad(p["close_deg_s"]) * dt, self.q3)
            self.q3 = torch.where(opening & (self.q3 > rad(p["open_to_deg"])), self.q3 - rad(p["open_deg_s"]) * dt, self.q3).clamp(0.0, Q_MAX)
            done = torch.stack((
                (f >= p["press_n"]).all(dim=1) | (self.clock >= p["close_max_s"]) | (self.q3 >= Q_MAX).all(dim=1),
                self.clock >= p["hold_s"], (self.q3 <= rad(p["open_to_deg"])).all(dim=1), self.clock >= p["rest_s"]), dim=1)
            nxt = done.gather(1, self.phase[:, None])[:, 0]
            self.phase = torch.where(nxt, (self.phase + 1) % 4, self.phase)
            self.clock = torch.where(nxt, torch.zeros_like(self.clock), self.clock)
            self.log.append(torch.cat((g.x[:, None], self.phase[:, None].float(), g.zh[:, None], self.q3.mean(dim=1, keepdim=True),
                                       q_meas, f), dim=1).cpu().numpy())  # x, phase, height, command, 3 flexions, 3 forces
            return 2.0 * self.q3 / Q_MAX - 1.0
        if p["sweep"]:
            self.opening[fresh] = False
            self.opening |= self.q_i >= rad(p["sweep_hi_deg"])
            self.q_i = torch.where(self.opening, self.q_i - rad(p["sweep_deg_s"]) * dt, self.q_i + rad(p["close_deg_s"]) * dt)
            q = self.q_i = self.q_i.clamp(0.0, Q_MAX)
        else:
            step = (-rad(p["ki_deg_mm_s"]) * 1e3 * e * dt).clamp(-rad(p["rate_deg_s"]) * dt, rad(p["rate_deg_s"]) * dt)
            self.q_i = (self.q_i + step).clamp(0.0, Q_MAX)
            q = (self.q_i - rad(p["kp_deg_mm"]) * 1e3 * e).clamp(0.0, Q_MAX)
        self.log.append(torch.cat((g.x[:, None], g.target()[:, None], g.zh[:, None], q[:, None], q_meas, self.force()),
                                  dim=1).cpu().numpy())  # x, target, height, command, 3 flexions, 3 forces
        return (2.0 * q / Q_MAX - 1.0)[:, None].expand(-1, 3).clone()
