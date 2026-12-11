# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Baoding balls (Stay in Touch): the palm-up CoDe v1 hand turns two balls around each other on its palm
(:mod:`.env_cfg`). V1S: the hand with the palm shell, bridge pads, link sleeves and pad-class PIP servos
(``code_v1_skin.json``); V1: the plain CoDe v1 hand, for comparison; V1R: V1's hand with 2R-DD fingers (a
revolute PIP, its servo housing on the joint; ``code_v1_rev.json``).

    uv run python scripts/rotate_cube/train.py --task CoDe-Baoding-V1S --experiment stay_in_touch_baoding --no_video
"""

import gymnasium as gym

for _key in ("V1S", "V1", "V1R"):
    for _sfx in ("", "-Eval"):
        gym.register(
            id=f"CoDe-Baoding-{_key}{_sfx}",
            entry_point="isaaclab.envs:ManagerBasedRLEnv",
            disable_env_checker=True,
            kwargs={
                "env_cfg_entry_point": f"{__name__}.env_cfg:Baoding{_key}{_sfx.lstrip('-')}EnvCfg",
                "rsl_rl_cfg_entry_point": f"{__name__}.agents:BaodingPPORunnerCfg",
                "default_agent": "rsl_rl",
            },
        )
