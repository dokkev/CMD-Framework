# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Baoding balls (Stay in Touch): the palm-up CoDe v1 hand turns two balls around each other on its palm, as Chinese
Baoding balls (or Boston Dynamics' Atlas hand rolling two balls in its palm).

Hands (``rotate_cube.grasp.HANDS``), every CoDe v1 variant with the same palm pad (``palm_pad*_pad`` boxes, 4 mm
under the heel, x -64..24 mm, y -62..12 mm, palmar face at z -21.5 mm, recessed where the digits' base segments sweep;
``scripts/stay_in_touch/palm_clearance.py``): ``V1`` (M0: discrete pads, ``code_v1.json``)
and ``V1S`` (M3: the pads extended over the joints and pad-class PIP servo colliders, ``code_v1_skin.json``), and ``V1R``
(pad-rigid-pad: 2R-DD fingers, a revolute PIP with its servo housing on the joint, ``code_v1_rev.json``). No linkage collision
in any.

Design choices (kept simple):

- palm up (``HAND_ROOT_POS``, ``HAND_ROOT_ROT_XYZW``: half a turn about the hand's x), gravity on;
- palm frame: the environment's axes (x toward the fingertips, y across the palm, z up, the palm normal) with the
  origin at the palm shell's face centre (hand frame (-17, -25, -21.5) mm: :data:`PALM_CENTER_HAND_M`), the same
  for V1 (whose palm housing then lies 4 mm or more below the origin);
- two rigid spheres, radius :data:`BALL_RADIUS_M`, mass :data:`BALL_MASS_KG`, :data:`BALL_SEPARATION_M` apart about
  the palm centre (+-:data:`CENTER_JITTER_M` in x and y, the pair at a uniform random yaw), :data:`SPAWN_LIFT_M` above
  the palm face, at rest;
- actions: every actuated joint (index/middle/ring abduction ``<f>_aa``, MCP flexion ``<f>_fe``, PIP ``<f>_pip_servo``
  commanded in flexion through the four-bar tables; the thumb's ``thumb_ro``, ``thumb_raa``, ``thumb_mcp``,
  ``thumb_ip``) as rotate_cube's relative targets (Hora): ``target = clamp(prev + (1/24) clip(a), q_lo, q_hi)``,
  limits from the description (PIP flexion 0-120 deg), PIP impedance scheduled in flexion;
- reset: the open pose (MCP :data:`OPEN_MCP_DEG`, PIP :data:`OPEN_PIP_DEG` flexion, abduction and thumb 0) with
  U(+-:data:`JOINT_NOISE_RAD`) on every actuated joint, so the flexed fingers cup the balls at the fingertip side;
- observations (actor): 3 frames of joint positions (normalised, PIP in flexion) and of the joint targets, the last
  action, both balls' palm-frame positions and linear velocities and the pair's yaw (sin, cos); the critic adds the
  balls' angular velocities and the pair's yaw rate;
- rewards: the pair's yaw rate about the palm normal, counter-clockwise seen from above the palm, clipped to
  +-:data:`ROT_CLIP_RAD_S`; penalties on the balls' distance from the palm centre beyond :data:`FREE_RADIUS_M`, their
  vertical speed, the action rate, the servo torque, and an early termination;
- terminations: a ball's centre :data:`DROP_M` below the palm face or :data:`LOST_RADIUS_M` from the palm centre
  (horizontally), a non-finite state, or :data:`EPISODE_S`.
"""

from __future__ import annotations

import math
import os

import numpy as np

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs import mdp as base_mdp
from isaaclab.managers import EventTermCfg, SceneEntityCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.spawners.materials import RigidBodyMaterialBaseCfg
from isaaclab.utils import configclass

from code_isaaclab import contact_model
from code_isaaclab.assets.description import Description
from code_isaaclab.contact_interface import PadProfile
from code_isaaclab.flexion_control import flexion_joint_pos_normalized
from code_isaaclab.hands import get_hand
from code_isaaclab.hands.code_variants import HAND_ROOT_POS
from code_isaaclab.hands.description_hands import register_description_hand
from code_isaaclab.loops import stiffen_env_mujoco_loops
from code_isaaclab.physics import HandPhysicsCfg, apply_hand_buffers

from ..rotate_cube.camera import recording_visualizer_cfg
from ..rotate_cube.grasp import FLEXION_DAMPING, FLEXION_STIFFNESS, HANDS
from ..rotate_cube.rotate_cube_mdp import RelativeFlexionActionCfg
from . import mdp

BALL_RADIUS_M = 0.0175
BALL_MASS_KG = 0.030
BALL_SEPARATION_M = 2 * BALL_RADIUS_M + 0.001
"""Centre distance at reset: 1 mm between the balls."""
PALM_CENTER_HAND_M = (-0.020, -0.034, -0.0215)
"""Where the pair is centred, on the palm pad's face (hand frame; the pad spans x -64..24 mm, y -62..12 mm at face
z -21.5 mm, with a void over the thumb's sweep at x -37..-13, y > -10: the pair, 36 mm apart, stays on the pad at any
angle)."""
SPAWN_LIFT_M = 0.001
CENTER_JITTER_M = 0.003
OPEN_MCP_DEG, OPEN_PIP_DEG = 20.0, 30.0
JOINT_NOISE_RAD = 0.05
ROT_CLIP_RAD_S = 3.0
FREE_RADIUS_M = 0.03
DROP_M = 0.030
LOST_RADIUS_M = 0.070
EPISODE_S = 20.0
TAU_MAX_NM = 1.03
"""XM335 stall torque at 11.1 V (rotate_cube's torque normaliser)."""
FINGERS = ("index", "middle", "ring")

VIDEO_VISUALS = os.environ.get("CODE_VIDEO_VISUALS") == "1"
"""Video clips only (``CODE_VIDEO_VISUALS=1``): the hand's visual meshes, a ground plane and a dome light."""


def palm_origin_env() -> tuple[float, float, float]:
    """:data:`PALM_CENTER_HAND_M` in the environment frame (palm up: hand (x, y, z) -> root + (x, -y, -z))."""
    p = np.asarray(HAND_ROOT_POS) + np.diag([1.0, -1.0, -1.0]) @ np.asarray(PALM_CENTER_HAND_M)
    return tuple(float(v) for v in p)


def open_joint_pos(desc: Description) -> dict[str, float]:
    """The open pose [rad]: MCP :data:`OPEN_MCP_DEG`, PIP :data:`OPEN_PIP_DEG` flexion (four-bar closed), abduction
    and thumb 0."""
    pose = {j["name"]: 0.0 for j in desc.joints}
    for f in FINGERS:
        pose[f"{f}_fe"] = math.radians(OPEN_MCP_DEG)
        for joint, deg in desc.closed_pose(f, OPEN_PIP_DEG).items():
            pose[joint] = math.radians(deg)
    return pose


@configclass
class SceneCfg(InteractiveSceneCfg):
    num_envs: int = 4096
    env_spacing: float = 0.5
    robot: ArticulationCfg = None
    ball_a: RigidObjectCfg = None
    ball_b: RigidObjectCfg = None
    ground: AssetBaseCfg = None
    light: AssetBaseCfg = None


@configclass
class ActionsCfg:
    joint_pos = RelativeFlexionActionCfg(asset_name="robot", joint_names=[], four_bar_tables={},
                                         flexion_limits_deg=(0.0, 120.0), flexion_stiffness=FLEXION_STIFFNESS,
                                         flexion_damping=FLEXION_DAMPING)  # fmt: skip


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(func=flexion_joint_pos_normalized, history_length=3, params={})
        joint_targets = ObsTerm(func=mdp.actuated_targets_normalized, history_length=3)
        prev_actions = ObsTerm(func=base_mdp.last_action)
        balls = ObsTerm(func=mdp.balls_obs)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    @configclass
    class CriticCfg(PolicyCfg):
        priv = ObsTerm(func=mdp.balls_priv)

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class RewardsCfg:
    """Isaac Lab scales every weight by the control step (1/30 s)."""

    rotation = RewTerm(func=mdp.PairRotation, weight=1.0, params={"clip": ROT_CLIP_RAD_S})
    """The pair's yaw rate [rad/s], counter-clockwise seen from above the palm (it runs first)."""
    off_centre = RewTerm(func=mdp.ball_off_centre, weight=-20.0, params={"free_radius_m": FREE_RADIUS_M})
    bounce = RewTerm(func=mdp.ball_lin_vel_z_l2, weight=-0.5)
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.005)
    torque = RewTerm(func=mdp.servo_torque_l2, weight=-0.1, params={"tau_max": TAU_MAX_NM, "asset_cfg": None})
    failure = RewTerm(func=base_mdp.is_terminated, weight=-60.0)
    """-2 once on a dropped or lost ball."""


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=base_mdp.time_out, time_out=True)
    ball_lost = DoneTerm(func=mdp.ball_lost, params={"drop_m": DROP_M, "radius_m": LOST_RADIUS_M})
    non_finite = DoneTerm(func=mdp.NonFinite)


@configclass
class EventCfg:
    reset_grasp = EventTermCfg(func=mdp.BaodingReset, mode="reset", params={})
    """Named as rotate_cube's reset: :class:`RelativeFlexionAction` restarts its targets from ``grasp_target``."""
    stiffen_loops: EventTermCfg | None = None


@configclass
class BaodingEnvCfg(ManagerBasedRLEnvCfg):
    hand_key: str = "V1S"
    evaluation: bool = False
    palm_origin: tuple = None
    contact_model: dict | None = None

    scene: SceneCfg = SceneCfg()
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    commands = None
    curriculum = None
    sim: SimulationCfg = SimulationCfg(
        dt=1 / 120, physics_material=RigidBodyMaterialBaseCfg(static_friction=1.0, dynamic_friction=1.0)
    )

    def __post_init__(self):
        desc_path = HANDS[self.hand_key]
        desc = Description.load(desc_path)
        # the fingers' pads crowned across their width; the palm pad stays flat (a crown across its 74 mm width would
        # be a dome the balls roll off)
        pads = tuple(b["name"] for body in desc.data["bodies"] for b in body.get("boxes", [])
                     if b["name"].endswith("_pad") and not b["name"].startswith("palm_pad")) + ("thumb_distal_pad",)
        profile = PadProfile("skin", crown_mm=2.0, across_width=True, pads=pads)
        self.palm_origin = palm_origin_env()
        z0 = BALL_RADIUS_M + SPAWN_LIFT_M

        def ball(name: str, sign: float, color) -> RigidObjectCfg:
            pos = np.asarray(self.palm_origin) + np.array([0.0, sign * BALL_SEPARATION_M / 2, z0])
            return RigidObjectCfg(
                prim_path=f"{{ENV_REGEX_NS}}/{name}",
                spawn=sim_utils.SphereCfg(
                    radius=BALL_RADIUS_M, rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
                    mass_props=sim_utils.MassCfg(mass=BALL_MASS_KG), collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                    activate_contact_sensors=True, visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=color)),
                init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(float(v) for v in pos), rot=(0.0, 0.0, 0.0, 1.0)),
            )  # fmt: skip

        # prims "object_*": the contact model treats shapes under ".../object" as the object (``shape_kind``)
        ball_a, ball_b = ball("object_a", -1.0, (0.85, 0.65, 0.2)), ball("object_b", 1.0, (0.3, 0.6, 0.8))
        name = register_description_hand(f"baoding_{self.hand_key}_{profile.key()}" + ("_vis" if VIDEO_VISUALS else ""),
                                         desc_path, ball_a, servo_saturation=(True, True), profile=profile,
                                         thumb_pad=True, visuals=VIDEO_VISUALS, servo_colliders=("pip",))  # fmt: skip
        spec = get_hand(name)
        if VIDEO_VISUALS:
            self.scene.ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
            self.scene.light = AssetBaseCfg(prim_path="/World/Light",
                                            spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75)))
        self.scene.robot = spec.robot_cfg.replace(
            init_state=spec.robot_cfg.init_state.replace(joint_pos=open_joint_pos(desc))
        )
        self.scene.ball_a, self.scene.ball_b = ball_a, ball_b

        actuated, tables = list(spec.actuated_joint_names), dict(spec.four_bar_tables)
        joints = SceneEntityCfg("robot", joint_names=actuated, preserve_order=True)
        self.actions.joint_pos.joint_names = actuated
        self.actions.joint_pos.four_bar_tables = tables
        for group in (self.observations.policy, self.observations.critic):
            group.joint_pos.params = {"asset_cfg": joints, "four_bar_tables": tables}
        self.rewards.torque.params["asset_cfg"] = joints
        self.events.reset_grasp.params = {
            "actuated": actuated, "four_bar_tables": tables, "joint_noise": JOINT_NOISE_RAD,
            "separation_m": BALL_SEPARATION_M, "center_jitter_m": CENTER_JITTER_M, "z_m": z0,
        }  # fmt: skip

        self.decimation = spec.decimation
        self.sim.render_interval = self.decimation
        self.episode_length_s = EPISODE_S
        self.sim.physics = HandPhysicsCfg()
        apply_hand_buffers(self.sim.physics, spec.mjwarp_buffers)
        contact_model.apply(self.sim.physics)
        self.contact_model = contact_model.describe()
        if spec.stiffen_mjwarp_loops:
            self.events.stiffen_loops = EventTermCfg(func=stiffen_env_mujoco_loops, mode="startup")
        self.sim.default_visualizer_cfg = recording_visualizer_cfg(self.scene.num_envs, self.scene.env_spacing)


for _key in ("V1S", "V1", "V1R"):
    for _sfx, _ev in (("", False), ("Eval", True)):
        _n = f"Baoding{_key}{_sfx}EnvCfg"
        globals()[_n] = configclass(type(_n, (BaodingEnvCfg,), {"hand_key": _key, "evaluation": _ev}))
