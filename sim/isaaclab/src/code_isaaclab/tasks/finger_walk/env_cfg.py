# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Finger walk (attempt 7b', ``docs/experimental/rl_pip_only.md``): the palm-up hand with the MCPs, abductions and the
thumb held; the index, middle and ring PIPs (flexion 0-120 deg) roll a cylinder lying across the proximal pads toward
the MCPs and back out to alternating targets. A distal pad pressing on the cylinder's top rolls it toward the MCP when
the finger flexes and toward the tips when it extends; one stroke moves it a limited distance, so the fingers lift,
return and press again (gaiting). With the MCPs locked the fingertips cannot reach the palm itself: "the palm" here is
the proximal pad face.

Face frame (``grasp.face_frame`` at MCP 0, each hand's own pad face): x along the face toward the tips, y across, z
the outward normal. The cylinder starts at rest on the pads at x uniform in :data:`START_X_M`; targets alternate between
:data:`TARGETS_M` (the first one drawn per episode)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

import os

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
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.sim.spawners.materials import RigidBodyMaterialBaseCfg
from isaaclab.utils import configclass

from code_isaaclab import contact_model
from code_isaaclab.assets.description import Description
from code_isaaclab.contact_interface import PadProfile
from code_isaaclab.flexion_control import FlexionEMAActionCfg, flexion_joint_pos_normalized
from code_isaaclab.hands import get_hand
from code_isaaclab.hands.description_hands import register_description_hand
from code_isaaclab.loops import stiffen_env_mujoco_loops
from code_isaaclab.physics import HandPhysicsCfg, apply_hand_buffers

from ..finger_relay.env_cfg import TOUCH, default_joint_pos
from ..rotate_cube.camera import recording_visualizer_cfg
from ..rotate_cube.grasp import FLEXION_DAMPING, FLEXION_STIFFNESS, HANDS, _matrix_to_quat_xyzw, face_frame
from . import mdp
from .grid import GRID, TOUCH_BODY

FINGERS = ("index", "middle", "ring")
ACTING = tuple(f"{f}_pip_servo" for f in FINGERS)
RADIUS_M, LENGTH_M, MASS_KG = 0.015, 0.070, 0.030
BALL_RADIUS_M, BALL_Y_M = 0.015, 0.0125  # Stay in Touch ball rolling: a ball across two fingers (25 mm pitch)
START_X_M = (0.028, 0.042)
TARGETS_M = (0.020, 0.045)
SUCCESS_M, HOLD_STEPS = 0.004, 3
X_MAX_M, Z_MIN_M, Y_MAX_M = 0.090, -0.010, 0.040
EPISODE_S = 10.0
START_MAX_DEG = 25



VIDEO_VISUALS = os.environ.get("CODE_VIDEO_VISUALS") == "1"
"""Video clips only (``CODE_VIDEO_VISUALS=1``): the hand's visual meshes, a ground plane and a dome light. Off by
default, so training and evaluation build the same collision-only scene as before."""

@configclass
class SceneCfg(InteractiveSceneCfg):
    num_envs: int = 4096
    env_spacing: float = 0.5
    robot: ArticulationCfg = None
    object: RigidObjectCfg = None
    tip_touch: ContactSensorCfg = None
    ground: AssetBaseCfg = None
    light: AssetBaseCfg = None


@configclass
class ActionsCfg:
    joint_pos = FlexionEMAActionCfg(asset_name="robot", joint_names=list(ACTING), four_bar_tables={}, alpha=0.5,
                                    flexion_limits_deg=(0.0, 120.0), flexion_stiffness=FLEXION_STIFFNESS,
                                    flexion_damping=FLEXION_DAMPING)  # fmt: skip


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        prev_actions = ObsTerm(func=base_mdp.last_action)
        pip = ObsTerm(func=flexion_joint_pos_normalized, params={})
        cyl = ObsTerm(func=mdp.walk_obs)
        direction: ObsTerm | None = None
        """The target direction only (the touch+direction variant)."""
        touch = ObsTerm(func=mdp.tip_touch, params=dict(TOUCH))

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True
            self.history_length = 5

    @configclass
    class CriticCfg(ObsGroup):
        prev_actions = ObsTerm(func=base_mdp.last_action)
        pip = ObsTerm(func=flexion_joint_pos_normalized, params={})
        cyl = ObsTerm(func=mdp.walk_obs)
        priv = ObsTerm(func=mdp.walk_priv)
        touch = ObsTerm(func=mdp.tip_touch, params={**TOUCH, "force_noise": 0.0, "flip_prob": 0.0})

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True
            self.history_length = 1

    policy: PolicyCfg = PolicyCfg()
    critic: CriticCfg = CriticCfg()


@configclass
class RewardsCfg:
    walk_goal = RewTerm(func=mdp.WalkGoal, weight=1.0, params={})
    progress = RewTerm(func=mdp.walk_progress, weight=3000.0, params={"clip_m": 0.01})
    """x step_dt: 100 per metre walked toward the target (1 per cm)."""
    bonus = RewTerm(func=mdp.goal_bonus, weight=2.0)
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    off = RewTerm(func=base_mdp.is_terminated, weight=-60.0)
    """-2 per episode that ends early (x step_dt): the cylinder off the fingers."""


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=base_mdp.time_out, time_out=True)
    cylinder_off = DoneTerm(func=mdp.cylinder_off, params={"x_max_m": X_MAX_M, "z_min_m": Z_MIN_M, "y_max_m": Y_MAX_M})
    non_finite = DoneTerm(func=mdp.NonFinite)


@configclass
class EventCfg:
    reset = EventTermCfg(func=mdp.reset_hand_and_cylinder, mode="reset", params={})


@configclass
class FingerWalkEnvCfg(ManagerBasedRLEnvCfg):
    hand_key: str = "O"
    object_observed: bool = True
    """False: the actor sees no cylinder state (touch, joints and actions only; the critic keeps it)."""
    object_noise: dict | None = None
    """Attempt 8: the actor's cylinder position delayed and noisy (``mdp.walk_obs_noisy`` parameters); None: exact."""
    direction_observed: bool = False
    """With ``object_observed`` False: the actor also sees the sign of the target error (+1 / -1), nothing more."""
    evaluation: bool = False
    contact_model: dict | None = None
    object_shape: str = os.environ.get("CODE_WALK_SHAPE", "cylinder")
    """Stay in Touch's ball rolling: ``"sphere"`` (radius BALL_RADIUS_M, between two fingers at face y BALL_Y_M).
    ``"box"``: a square bar of side 2 x radius lying across the fingers, a face down; ``"diamond"``: the same bar
    started on an edge (turned 45 deg about its axis). ``"capsule"``: the cylinder with hemispherical ends, same
    overall length. ``CODE_WALK_SHAPE``, ``audit_walk.py --shape``."""
    object_radius_m: float | None = float(os.environ["CODE_WALK_RADIUS_MM"]) * 1e-3 if os.environ.get("CODE_WALK_RADIUS_MM") else None
    """The object's radius; None: the task's (RADIUS_M, BALL_RADIUS_M). Stay in Touch's joint sweep sets it with
    ``CODE_WALK_RADIUS_MM`` (read when the task is imported; ``audit_walk.py --radius_mm``)."""
    tilt_deg: float = float(os.environ.get("CODE_WALK_TILT_DEG", 0.0))
    """Gravity turned about the face's y by this angle, as if the hand were pitched tips-down (positive) or tips-up
    (``CODE_WALK_TILT_DEG``, ``audit_walk.py --tilt_deg``): the object rolls toward the tips or the MCP when free."""
    touch_body: str = "distal"
    """The body carrying each finger's distal pad, which the touch sensor filters (the fixed-axis hands: servo_link)."""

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
        profile = PadProfile("dome1x1", crown_mm=1.0, crown_wid_mm=1.0)
        if self.hand_key in ("OC", "OB", "V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):  # Stay in Touch: added boxes stay flat; the six pads keep the dome
            meta = json.loads(Path(desc_path).read_text())
            meta_bodies, meta_pads = meta["bodies"], meta["pads"]
            meta = meta.get("stay_in_touch_cover") or meta["code_v1"]
            crown = {"V1EF": 0.0, "V1ED": 3.0}.get(self.hand_key, 1.0)  # Stay in Touch pad-shape comparison: flat, a 3 mm dome
            profile = PadProfile(f"dome{crown:g}", crown_mm=crown, crown_wid_mm=crown, pads=tuple(meta["original_pads"])) if crown != 1.0 else PadProfile("dome1x1", crown_mm=1.0, crown_wid_mm=1.0, pads=tuple(meta["original_pads"]))
            if self.hand_key in ("V1EA1", "V1EA3", "V1EC", "V1EFR", "V1B", "V1CB", "V1CB2", "V1RB"):  # arched across the width only (user, 2026-12-10): level along the
                # finger and over the joint, the six pads and their bridges alike
                arch = 3.0 if self.hand_key == "V1EA3" else 1.0
                names = tuple(b["name"] for body in meta_bodies for b in body.get("boxes", [])
                              if b["name"].endswith(("_proximal_pad", "_distal_pad", "_bridge_pad")))
                profile = PadProfile(f"arch{arch:g}", crown_mm=arch, across_width=True, pads=names)
                if self.hand_key in ("V1B", "V1CB", "V1CB2", "V1RB"):  # set B: like a human finger (user, 2026-12-10): the whole
                    # half-ellipse across the width (no flat), extruded along the finger
                    profile = PadProfile("ellipse", ellipse_mm=float(meta_pads["thickness_mm"]), across_width=True, pads=names)
                if self.hand_key in ("V1EC", "V1EFR"):  # SiT Study 3: Study 2's C (half-ellipse) and F (rounded flat: the
                    # ellipse 1.5 x the thickness, truncated) on V1W's base (V1E, flat bridges), so only the face differs
                    t = float(meta_pads["thickness_mm"])
                    profile = PadProfile("ellipse", ellipse_mm=t * (1.5 if self.hand_key == "V1EFR" else 1.0), across_width=True, pads=names)
            if "bumps" in meta:  # V1S6: sphere-bump pads; the base boxes stay flat (spheres are primitives, no profile)
                profile = PadProfile("flat", pads=tuple(n_ for body in meta_bodies for n_ in [b_["name"] for b_ in body.get("boxes", []) if b_["name"].endswith("_pad")]))
            if "wave" in meta:  # V1W: every crest of the sine face is a small dome of the wave's amplitude
                a_mm = 2.0 * float(meta["wave"]["amp_mm"])  # a crest is 2 amp high on the trough-level base
                profile = PadProfile("wave", crown_mm=a_mm, crown_wid_mm=a_mm, dome_grid=(5, 5), pads=tuple(meta["original_pads"]))
        o, r = face_frame(desc, 0.0)
        rot = np.asarray(r).reshape(3, 3)
        sx = 1.0
        if self.hand_key in ("V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):  # Stay in Touch: CoDe v1's proximal pad is shorter than O's (44 mm):
            # the start range and the targets scale with where it ends, so the targets keep their place relative to
            # the pad's end (V1 and V1C 39.8 mm: 0.905; V1R, the 2R-DD's pad from 9.5 to 38.9 mm: 0.884)
            sx = float(json.loads(Path(desc_path).read_text())["pads"]["proximal_end_mm"]) / 44.0
        start_x = tuple(v * sx for v in START_X_M)
        if os.environ.get("CODE_WALK_START_MM"):  # Stay in Touch: the object started elsewhere, e.g. over the PIP joint
            start_x = tuple(1e-3 * float(v) for v in os.environ["CODE_WALK_START_MM"].split(","))
        targets = tuple(v * sx for v in TARGETS_M)
        ball = self.object_shape == "sphere"
        radius = self.object_radius_m or (BALL_RADIUS_M if ball else RADIUS_M)
        bar = self.object_shape in ("box", "diamond")
        z0 = radius * (math.sqrt(2.0) if self.object_shape == "diamond" else 1.0) + 0.0015  # dropped onto the domed pads
        y0 = BALL_Y_M if ball else 0.0
        start = np.asarray(o) + rot @ np.array([sum(start_x) / 2, y0, z0])
        c45 = math.sqrt(0.5)
        turn = np.array([[c45, 0, c45], [0, 1, 0], [-c45, 0, c45]]) if self.object_shape == "diamond" else np.eye(3)
        common = dict(rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(), mass_props=sim_utils.MassCfg(mass=MASS_KG),
                      collision_props=sim_utils.UsdPhysicsCollisionCfg(), activate_contact_sensors=True,
                      visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.3, 0.6, 0.8)))
        obj = RigidObjectCfg(
            prim_path="{ENV_REGEX_NS}/object",
            spawn=(sim_utils.SphereCfg(radius=radius, **common) if ball else
                   sim_utils.CuboidCfg(size=(2 * radius, LENGTH_M, 2 * radius), **common) if bar else
                   sim_utils.CapsuleCfg(radius=radius, height=LENGTH_M - 2 * radius, axis="Y", **common)
                   if self.object_shape == "capsule" else
                   sim_utils.CylinderCfg(radius=radius, height=LENGTH_M, axis="Y", **common)),
            init_state=RigidObjectCfg.InitialStateCfg(pos=tuple(float(v) for v in start), rot=_matrix_to_quat_xyzw(rot @ turn)),
        )  # fmt: skip
        name = register_description_hand(f"finger_walk_{self.hand_key}_{profile.key()}" + ("_ball" if ball else "") + (f"_{self.object_shape}" if bar or self.object_shape == "capsule" else "")
                                         + (f"_r{1e3 * radius:g}" if self.object_radius_m else "")
                                         + ("_vis" if VIDEO_VISUALS else ""), desc_path, obj,
                                         servo_saturation=(True, True), profile=profile, thumb_pad=True,
                                         visuals=VIDEO_VISUALS, servo_colliders=("pip",))  # fmt: skip
        spec = get_hand(name)
        if VIDEO_VISUALS:
            self.scene.ground = AssetBaseCfg(prim_path="/World/ground", spawn=sim_utils.GroundPlaneCfg())
            self.scene.light = AssetBaseCfg(prim_path="/World/Light",
                                            spawn=sim_utils.DomeLightCfg(intensity=2000.0, color=(0.75, 0.75, 0.75)))
        self.scene.robot = spec.robot_cfg.replace(
            init_state=spec.robot_cfg.init_state.replace(joint_pos=default_joint_pos(desc))
        )
        self.scene.object = obj
        self.scene.tip_touch = ContactSensorCfg(
            prim_path="{ENV_REGEX_NS}/object",
            filter_prim_paths_expr=[f"{{ENV_REGEX_NS}}/Robot/{f}_{self.touch_body}" for f in FINGERS],
        )
        face = {"face_origin": tuple(float(v) for v in o), "face_rot": tuple(float(v) for v in rot.reshape(-1))}
        self.rewards.walk_goal.params = {**face, "targets_m": targets, "success_m": SUCCESS_M,
                                         "hold_steps": HOLD_STEPS}  # fmt: skip
        self.events.reset.params = {
            "robot_cfg": SceneEntityCfg("robot"), **face, "x_range_m": start_x, "z_m": z0, "y_m": y0,
            "start_poses": {  # (a revolute PIP, V1R: the servo joint alone)
                f: {"joints": [j for j in (f"{f}_pip_servo", f"{f}_a", f"{f}_b") if j in desc.closed_pose(f, 0.0)],
                    "rad": [[math.radians(desc.closed_pose(f, float(q))[j])
                             for j in (f"{f}_pip_servo", f"{f}_a", f"{f}_b") if j in desc.closed_pose(f, 0.0)]
                            for q in range(0, START_MAX_DEG + 1)]}
                for f in FINGERS
            },
        }  # fmt: skip
        tables = dict(spec.four_bar_tables)
        self.actions.joint_pos.four_bar_tables = tables
        joints = SceneEntityCfg("robot", joint_names=list(ACTING), preserve_order=True)
        for group in (self.observations.policy, self.observations.critic):
            group.pip.params = {"asset_cfg": joints, "four_bar_tables": tables}
        if not self.object_observed:
            self.observations.policy.cyl = None
        elif self.object_noise:
            self.observations.policy.cyl = ObsTerm(func=mdp.walk_obs_noisy, params=dict(self.object_noise))
        if self.direction_observed:
            self.observations.policy.direction = ObsTerm(func=mdp.walk_direction)
        self.decimation = spec.decimation
        self.sim.render_interval = self.decimation
        if self.tilt_deg:
            t = np.radians(self.tilt_deg)
            self.sim.gravity = tuple(float(v) for v in 9.81 * (np.sin(t) * rot[:, 0] - np.cos(t) * rot[:, 2]))
        self.episode_length_s = EPISODE_S
        self.sim.physics = HandPhysicsCfg()
        apply_hand_buffers(self.sim.physics, spec.mjwarp_buffers)
        if self.hand_key == "V1S6" and float(os.environ.get("CODE_SPHERE_PAD_GAP", "0.002")) > 0.005:  # 114 sphere bumps:
            # with a sphere-pad gap near Newton's 10 mm default, 255-297 candidate contacts per env exceed the 256-per-world
            # share (SiT Study 2 Experiment D); size the buffers as V1W's. The default 2 mm gap (contact_model) keeps the
            # default buffers (Experiment D2).
            apply_hand_buffers(self.sim.physics, {"njmax": 2600, "nconmax": 600})
        if self.hand_key == "V1W":  # 183 crests: an object touches tens of them at once (the default 70 contacts overflow,
            # and the dropped contacts let the object through)
            apply_hand_buffers(self.sim.physics, {"njmax": 2600, "nconmax": 600})
        contact_model.apply(self.sim.physics)
        self.contact_model = contact_model.describe()
        if spec.stiffen_mjwarp_loops:
            self.events.stiffen_loops = EventTermCfg(func=stiffen_env_mujoco_loops, mode="startup")
        self.sim.default_visualizer_cfg = recording_visualizer_cfg(self.scene.num_envs, self.scene.env_spacing)


@configclass
class FingerWalkOEnvCfg(FingerWalkEnvCfg):
    hand_key = "O"


@configclass
class FingerWalkOTouchEnvCfg(FingerWalkEnvCfg):
    hand_key = "O"
    object_observed = False


@configclass
class FingerWalkOTouchDirEnvCfg(FingerWalkEnvCfg):
    hand_key = "O"
    object_observed = False
    direction_observed = True


OBS_NOISE = {"ObsS": {"pos_amp_m": 0.002, "delay_steps": (3, 6)},
             "ObsL": {"pos_amp_m": 0.008, "delay_steps": (3, 6)}}
"""Attempt 8's observation levels: the cylinder position +-2 mm (a vision tracker) or +-8 mm, 100-200 ms late."""
for _v, _noise in OBS_NOISE.items():
    _n = f"FingerWalkO{_v}EnvCfg"
    globals()[_n] = configclass(type(_n, (FingerWalkEnvCfg,), {"hand_key": "O", "object_noise": _noise}))
    for _key in ("O", "R", "U", "R5", "U5", "R9", "U9", "OC", "OB", "V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):
        _n = f"FingerWalk{_key}{_v}EvalEnvCfg"
        globals()[_n] = configclass(type(_n, (FingerWalkEnvCfg,), {"hand_key": _key, "object_noise": _noise,
                                                                    "evaluation": True}))

FingerWalkOCEnvCfg = configclass(type("FingerWalkOCEnvCfg", (FingerWalkEnvCfg,), {"hand_key": "OC"}))
FingerWalkOBEnvCfg = configclass(type("FingerWalkOBEnvCfg", (FingerWalkEnvCfg,), {"hand_key": "OB"}))
FingerWalkV1EnvCfg = configclass(type("FingerWalkV1EnvCfg", (FingerWalkEnvCfg,), {"hand_key": "V1"}))
FingerWalkV1CEnvCfg = configclass(type("FingerWalkV1CEnvCfg", (FingerWalkEnvCfg,), {"hand_key": "V1C"}))
FingerWalkV1REnvCfg = configclass(type("FingerWalkV1REnvCfg", (FingerWalkEnvCfg,), {"hand_key": "V1R"}))
for _key in ("V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):  # Stay in Touch: ball rolling (the walk with a ball between two fingers)
    globals()[f"FingerBall{_key}EnvCfg"] = configclass(type(f"FingerBall{_key}EnvCfg", (FingerWalkEnvCfg,),
                                                           {"hand_key": _key, "object_shape": "sphere"}))
    globals()[f"FingerBall{_key}EvalEnvCfg"] = configclass(type(f"FingerBall{_key}EvalEnvCfg", (FingerWalkEnvCfg,),
                                                               {"hand_key": _key, "object_shape": "sphere",
                                                                "evaluation": True}))
for _key in ("O", "R", "U", "R5", "U5", "R9", "U9", "OC", "OB", "V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):
    for _v, _obs, _dir in (("", True, False), ("Touch", False, False), ("TouchDir", False, True)):
        _n = f"FingerWalk{_key}{_v}EvalEnvCfg"
        globals()[_n] = configclass(type(_n, (FingerWalkEnvCfg,), {"hand_key": _key, "object_observed": _obs,
                                                                    "direction_observed": _dir, "evaluation": True}))

for _key in ("V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB"):  # SiT: training
    # configurations of the hands registered for training without one (V1, V1C, V1R, OC, OB have theirs above)
    globals()[f"FingerWalk{_key}EnvCfg"] = configclass(type(f"FingerWalk{_key}EnvCfg", (FingerWalkEnvCfg,), {"hand_key": _key}))

for _key in GRID:  # attempt 9: the Study 3 hand grid, closed loop only (training and evaluation)
    for _sfx, _ev in (("", False), ("Eval", True)):
        _n = f"FingerWalk{_key}{_sfx}EnvCfg"
        globals()[_n] = configclass(type(_n, (FingerWalkEnvCfg,), {"hand_key": _key, "evaluation": _ev,
                                                                    "touch_body": TOUCH_BODY[_key]}))
