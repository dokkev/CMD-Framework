# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Finger walk (attempt 7b', ``docs/experimental/rl_pip_only.md``): three PIPs roll a cylinder along the proximal pads
to alternating targets, MCP locked."""

import gymnasium as gym

for _v in ("", "Touch", "TouchDir", "ObsS", "ObsL"):
    gym.register(
        id="CoDe-Finger-Walk-O" + (f"-{_v}" if _v else ""),
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.env_cfg:FingerWalkO{_v}EnvCfg",
            "rsl_rl_cfg_entry_point": f"{__name__}.agents:FingerWalkPPORunnerCfg",
            "default_agent": "rsl_rl",
        },
    )
    for _key in ("O", "R", "U", "R5", "U5", "R9", "U9", "OC", "OB", "V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):
        gym.register(
            id=f"CoDe-Finger-Walk-{_key}" + (f"-{_v}" if _v else "") + "-Eval",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:FingerWalk{_key}{_v}EvalEnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.agents:FingerWalkPPORunnerCfg",
                "default_agent": "rsl_rl",
            },
        )

for _key in ("OC", "OB", "V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):  # Stay in Touch: O with the joint cover (OC) or the extended pads only (OB), trained like O
    gym.register(
        id=f"CoDe-Finger-Walk-{_key}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.env_cfg:FingerWalk{_key}EnvCfg",
            "rsl_rl_cfg_entry_point": f"{__name__}.agents:FingerWalkPPORunnerCfg",
            "default_agent": "rsl_rl",
        },
    )

for _key in ("V1", "V1C", "V1E", "V1W", "V1EF", "V1ED", "V1EA1", "V1EA3", "V1EC", "V1EFR", "V1S6", "V1B", "V1CB", "V1CB2", "V1RB", "V1R"):  # Stay in Touch: ball rolling across two fingers (the walk's reward and protocol)
    for _sfx in ("", "-Eval"):
        gym.register(
            id=f"CoDe-Finger-Ball-{_key}{_sfx}",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:FingerBall{_key}{_sfx.lstrip('-')}EnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.agents:FingerWalkPPORunnerCfg",
                "default_agent": "rsl_rl",
            },
        )

from .grid import GRID  # noqa: E402

for _key in GRID:  # attempt 9: the Study 3 hand grid (closed loop)
    for _sfx in ("", "-Eval"):
        gym.register(
            id=f"CoDe-Finger-Walk-{_key}{_sfx}",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:FingerWalk{_key}{_sfx.lstrip('-')}EnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.agents:FingerWalkPPORunnerCfg",
                "default_agent": "rsl_rl",
            },
        )
