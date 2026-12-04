# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""ARISTO Jenga: a floating ARISTO hand (``code_isaaclab.assets.aristo``) pinches the centre block of a Jenga tower's
middle layer between the index (above) and the thumb (below) and pulls it out (``pull``), or pushes a pinched block
back into the empty slot (``insert``). Blind: the policy sees the hand's joints, its own pose, its previous action and
the three fingertip contact forces; the critic also sees the block and the tower.

World (environment) frame: a 9-layer tower (blocks 150 x 50 x 30 mm, twice the standard size) on a 0.24 m pedestal, centred at x = y = 0.
Even layers lie along x (the target's layer 4 among them), odd layers along y. The target slot's centre is
:data:`SEAT`; the slot opens toward -x, and ``out_m`` is how far the target's centre lies toward -x of it.

- pull: the target starts 50 mm out, pinched; success when it is 160 mm out (fully clear of the tower by 10 mm).
- insert: the target starts 120 mm out (30 mm in the slot), pinched and aligned with it; success when it is back to
  45 mm out, past the pull's start (50 mm). The pads cover the block's outer 33 mm, so a held block can go in only to
  about 36 mm out before the fingers reach the tower face.

The hand's start pose is :data:`PINCH` (``scripts/aristo/pinch_ik.py``): pads 34 mm apart between the tactile
frames (open: at contact with the 30 mm block). The squeeze targets
turn only the index MCP (joint5, +0.044 rad: its pad 4 mm down) and the thumb MCP (joint3, -0.045 rad: 5 mm up),
about 4 N each at the drives' 10 N m/rad, so the pinch presses the block without lifting it into the layer above
(an IK squeeze moved the thumb alone and lifted the block 4 mm, dragging the upper tower)."""

from __future__ import annotations

import math
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg, RigidObjectCollectionCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs import mdp as base_mdp
from isaaclab.envs.mdp.actions.actions_cfg import RelativeJointPositionActionCfg
from isaaclab.managers import EventTermCfg
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.spawners.materials import RigidBodyMaterialBaseCfg
from isaaclab.utils import configclass
import os

from isaaclab_newton.physics import MJWarpSolverCfg, NewtonCfg, NewtonShapeCfg

from code_isaaclab.assets.aristo import FINGER_JOINTS, FLOAT_JOINTS, write_usd

from ..rotate_cube.camera import env0_origin, recording_visualizer_cfg
from . import mdp

SIM_ROOT = Path(__file__).resolve().parents[4]
USD = SIM_ROOT / "logs" / "aristo" / "aristo_floating_v1.usda"

BLOCK = (0.150, 0.050, 0.030)
BLOCK_MASS = 0.060
BLOCK_MU = (0.35, 0.30)
CONTACT_KE = float(os.environ.get("ARISTO_CONTACT_KE", 2.0e4))
CONTACT_KD = float(os.environ.get("ARISTO_CONTACT_KD", 300.0))
CONE = os.environ.get("ARISTO_CONE", "elliptic")
IMPRATIO = float(os.environ.get("ARISTO_IMPRATIO", 10.0))
BLOCK_SOLIMP = tuple(float(v) for v in os.environ.get("ARISTO_SOLIMP", "0.9,0.95,0.001,0.5,2").split(","))
"""MuJoCo solimp of the block colliders (MuJoCo's default 0.9, 0.95, 0.001, 0.5, 2)."""
"""Contact stiffness [N/m] and damping of every shape (Newton's default 2.5e3 / 100 lets each layer sink 0.5 mm and
the stacked blocks creep along a pulled block)."""
"""Wood on wood, static and dynamic (the hand's pads use the scene default, 1.0)."""
"""A Jenga block at twice the standard size (ARISTO's fingers are about 0.24 m long), light wood."""
LAYERS, TARGET_LAYER = 9, 4
PEDESTAL = (0.24, 0.24, 0.30)
GAP = 0.0008
"""Clearance between neighbouring blocks in a layer (each block 0.8 mm narrower than its pitch)."""
SEAT = (0.0, 0.0, PEDESTAL[2] + BLOCK[2] * TARGET_LAYER + BLOCK[2] / 2)

PINCH = {
    "open": {"joint1": 0.0, "joint2": 0.0, "joint3": 0.0410, "joint4": -0.0402, "joint5": 0.8857, "joint6": -0.8849,
             "joint7": 1.0, "joint8": 1.5},
    "squeeze": {"joint1": 0.0, "joint2": 0.0, "joint3": -0.0040, "joint4": -0.0402, "joint5": 0.9300,
                "joint6": -0.8849, "joint7": 1.0, "joint8": 1.5},
    "centre": (0.20326, 0.0385, -0.05900),
}  # fmt: skip
ACTED = ("joint3", "joint4", "joint5", "joint6")
"""The policy's finger motors: thumb and index flexion. joint1 and joint2 (the thumb's base rotation and abduction)
stay at 0 and the middle finger stays curled (joint7 = 1.0, joint8 = 1.5) out of the way, all held by their drives
at the default targets (user, 2026-12-04)."""
END_BEYOND_PINCH = -0.010
"""The block's end lies this far beyond the pinch centre toward the palm (negative: the pinch centre is 10 mm
inside the block, so the pads cover about 33 mm of it)."""
CAMERA_EYE, CAMERA_LOOKAT = (-0.20, -0.48, 0.55), (-0.13, 0.0, 0.40)
"""Video camera relative to environment 0's origin (from the -y side, above the target layer)."""


def tower_blocks() -> dict[str, tuple[tuple[float, float, float], bool]]:
    """Every block but the target: name -> (centre, along_x)."""
    out = {}
    pitch = BLOCK[1] + GAP
    for k in range(LAYERS):
        z = PEDESTAL[2] + BLOCK[2] * k + BLOCK[2] / 2
        along_x = k % 2 == 0
        for i, off in enumerate((-pitch, 0.0, pitch)):
            if k == TARGET_LAYER and i == 1:
                continue
            c = (0.0, off, z) if along_x else (off, 0.0, z)
            out[f"b{k}_{i}"] = (c, along_x)
    return out


def _block_cfg(prim: str, centre, along_x: bool, target: bool = False) -> RigidObjectCfg:
    from .block_usd import write_block_usd

    tag = f"{BLOCK[0]*1e3:g}x{BLOCK[1]*1e3:g}x{BLOCK[2]*1e3:g}_m{BLOCK_MASS*1e3:g}_mu{BLOCK_MU[0]:g}_" \
          f"si{'-'.join(f'{v:g}' for v in BLOCK_SOLIMP)}" + ("_target" if target else "")
    usd = write_block_usd(SIM_ROOT / "logs" / "aristo" / f"block_{tag}.usda", BLOCK, BLOCK_MASS, BLOCK_MU,
                          BLOCK_SOLIMP, 0, rgb=(0.85, 0.35, 0.25) if target else (0.86, 0.70, 0.48))
    q = (0.0, 0.0, 0.0, 1.0) if along_x else (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    return RigidObjectCfg(
        prim_path=prim,
        spawn=sim_utils.UsdFileCfg(usd_path=str(usd), activate_contact_sensors=target),
        init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(centre), rot=q),
    )


@configclass
class SceneCfg(InteractiveSceneCfg):
    num_envs: int = 1024
    env_spacing: float = 0.8
    robot: ArticulationCfg = None
    target: RigidObjectCfg = None
    tower: RigidObjectCollectionCfg = None
    pedestal: AssetBaseCfg = None
    touch: ContactSensorCfg = None
    ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
    light = AssetBaseCfg(prim_path="/World/Light",
                         spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75)))


@configclass
class ActionsCfg:
    hand = RelativeJointPositionActionCfg(asset_name="robot", joint_names=list(FLOAT_JOINTS), preserve_order=True,
                                          scale={"float_x": 0.002, "float_[yz]": 0.001, "float_r.*": 0.002},
                                          use_zero_offset=True)
    """Per 1/30 s step at action 1: 2 mm along the slot, 1 mm across, 0.002 rad (0.4 mm at the pinch, which lies 0.2 m
    in front of the rotation centre)."""
    fingers = mdp.EMAJointPositionActionCfg(asset_name="robot", joint_names=list(ACTED), preserve_order=True,
                                            scale=0.04, use_default_offset=True, alpha=0.2)
    """+-0.04 rad around the squeeze: the pads move about 4 mm, enough to set the grip force but not to let go."""


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        fingers = ObsTerm(func=mdp.joint_pos_rel, params={"names": []})
        finger_vel = ObsTerm(func=mdp.joint_vel_scaled, params={"names": [], "scale": 0.1})
        hand = ObsTerm(func=mdp.joint_pos_rel, params={"names": []})
        hand_vel = ObsTerm(func=mdp.joint_vel_scaled, params={"names": [], "scale": 0.1})
        prev_actions = ObsTerm(func=base_mdp.last_action)
        touch = ObsTerm(func=mdp.touch_obs, params={"max_force_n": 5.0, "noise": 0.1})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True
            self.history_length = 3

    @configclass
    class CriticCfg(ObsGroup):
        fingers = ObsTerm(func=mdp.joint_pos_rel, params={"names": []})
        finger_vel = ObsTerm(func=mdp.joint_vel_scaled, params={"names": [], "scale": 0.1})
        hand = ObsTerm(func=mdp.joint_pos_rel, params={"names": []})
        hand_vel = ObsTerm(func=mdp.joint_vel_scaled, params={"names": [], "scale": 0.1})
        prev_actions = ObsTerm(func=base_mdp.last_action)
        touch = ObsTerm(func=mdp.touch_obs, params={"max_force_n": 5.0, "noise": 0.0})
        target = ObsTerm(func=mdp.target_priv)
        tower = ObsTerm(func=mdp.tower_priv)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True
            self.history_length = 1

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class RewardsCfg:
    # Isaac Lab multiplies every term by step_dt (1/30 s); the comments give the per-episode scale
    progress = RewTerm(func=mdp.Progress, weight=1000.0)
    """1000 x (metres of progress): about 110 over the 110 mm pull, 75 over the 75 mm insertion."""
    held = RewTerm(func=mdp.grasp_held, weight=2.0, params={"min_force_n": 0.3})
    """2 per second with both the index and the thumb pressing on the block."""
    tower = RewTerm(func=mdp.tower_disturbance, weight=-1000.0, params={"deadband_m": 0.003})
    """-10 per second per centimetre of summed tower displacement beyond 3 mm per block. The stacked blocks creep
    along a pulled block at a rate that grows with its speed (MuJoCo's soft friction): slow pulls disturb less."""
    tilt = RewTerm(func=mdp.target_tilt, weight=-5.0)
    success = RewTerm(func=mdp.success, weight=1500.0)
    """+50 on the success step (the episode then ends)."""
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.3)
    fail = RewTerm(func=mdp.failed, weight=-1500.0, params={"tower_max_m": 0.02, "drop_m": 0.04})
    """-50 on the failure step."""


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=base_mdp.time_out, time_out=True)
    success = DoneTerm(func=mdp.succeeded)
    failed = DoneTerm(func=mdp.failed, params={"tower_max_m": 0.02, "drop_m": 0.04})


@configclass
class EventCfg:
    reset = EventTermCfg(func=mdp.reset_scene, mode="reset", params={})


@configclass
class AristoJengaEnvCfg(ManagerBasedRLEnvCfg):
    mode: str = "pull"
    start_out_m: float = 0.050
    goal_out_m: float = 0.160
    seat_x: float = SEAT[0]
    seat_pos: tuple = SEAT
    tower_init: dict = None

    scene: SceneCfg = SceneCfg()
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    commands = None
    curriculum = None
    sim: SimulationCfg = SimulationCfg(
        dt=1 / 240, physics_material=RigidBodyMaterialBaseCfg(static_friction=1.0, dynamic_friction=1.0)
    )

    def __post_init__(self):
        if not USD.exists():
            write_usd(USD)
        blocks = tower_blocks()
        self.tower_init = {n: c for n, (c, _) in blocks.items()}
        self.scene.tower = RigidObjectCollectionCfg(rigid_objects={
            n: _block_cfg(f"{{ENV_REGEX_NS}}/{n}", c, ax) for n, (c, ax) in blocks.items()})
        start = (SEAT[0] - self.start_out_m, SEAT[1], SEAT[2])
        self.scene.target = _block_cfg("{ENV_REGEX_NS}/target", start, True, target=True)
        self.scene.pedestal = AssetBaseCfg(
            prim_path="{ENV_REGEX_NS}/pedestal",
            spawn=sim_utils.CuboidCfg(size=PEDESTAL, collision_props=sim_utils.UsdPhysicsCollisionCfg(),
                                      visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.3, 0.3, 0.32))),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, PEDESTAL[2] / 2)),
        )  # fmt: skip
        # the hand: the block's end (the -x face centre) END_BEYOND_PINCH beyond the pinch centre
        end_x = start[0] - BLOCK[0] / 2
        c = PINCH["centre"]
        hand = {"float_x": end_x - END_BEYOND_PINCH - c[0], "float_y": SEAT[1] - c[1], "float_z": SEAT[2] - c[2],
                "float_rx": 0.0, "float_ry": 0.0, "float_rz": 0.0}
        self.scene.robot = ArticulationCfg(
            prim_path="{ENV_REGEX_NS}/Robot",
            spawn=sim_utils.UsdFileCfg(usd_path=str(USD), activate_contact_sensors=True),
            init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.0), joint_pos={**hand, **PINCH["squeeze"]}),
            actuators={
                "hand_pos": ImplicitActuatorCfg(joint_names_expr=["float_[xyz]"], stiffness=3000.0, damping=150.0,
                                                effort_limit_sim=200.0),
                "hand_rot": ImplicitActuatorCfg(joint_names_expr=["float_r.*"], stiffness=60.0, damping=3.0,
                                                effort_limit_sim=50.0),
                "fingers": ImplicitActuatorCfg(joint_names_expr=["joint[1-8]"], stiffness=10.0, damping=0.3,
                                               effort_limit_sim=3.0),
            },
        )  # fmt: skip
        self.scene.touch = ContactSensorCfg(
            prim_path="{ENV_REGEX_NS}/target",
            filter_prim_paths_expr=[f"{{ENV_REGEX_NS}}/Robot/{f}_distal" for f in ("index", "middle", "thumb")],
        )
        for g in (self.observations.policy, self.observations.critic):
            g.fingers.params = {"names": list(ACTED)}
            g.finger_vel.params = {"names": list(ACTED), "scale": 0.1}
            g.hand.params = {"names": list(FLOAT_JOINTS)}
            g.hand_vel.params = {"names": list(FLOAT_JOINTS), "scale": 0.1}
        self.events.reset.params = {"open_pose": PINCH["open"], "hand_noise_m": 0.001, "start_out_m": self.start_out_m}
        self.decimation = 8
        self.sim.render_interval = self.decimation
        self.episode_length_s = 12.0
        # 1/240 s x 2 substeps: 1/120 s or one substep lets the stacked tower jitter apart (scripts/aristo/bench.py)
        self.sim.physics = NewtonCfg(
            solver_cfg=MJWarpSolverCfg(integrator="implicitfast", njmax=1024, nconmax=256, impratio=IMPRATIO,
                                       cone=CONE, update_data_interval=2),
            num_substeps=2,
            default_shape_cfg=NewtonShapeCfg(ke=CONTACT_KE, kd=CONTACT_KD),
        )  # fmt: skip
        vis = recording_visualizer_cfg(self.scene.num_envs, self.scene.env_spacing)
        o = env0_origin(self.scene.num_envs, self.scene.env_spacing)  # side view of env 0: hand, block and tower
        vis.eye = tuple(round(o[i] + CAMERA_EYE[i], 4) for i in range(3))
        vis.lookat = tuple(round(o[i] + CAMERA_LOOKAT[i], 4) for i in range(3))
        self.sim.default_visualizer_cfg = vis


@configclass
class AristoJengaPullEnvCfg(AristoJengaEnvCfg):
    mode = "pull"


@configclass
class AristoJengaInsertEnvCfg(AristoJengaEnvCfg):
    mode = "insert"
    start_out_m = 0.120
    goal_out_m = 0.045
