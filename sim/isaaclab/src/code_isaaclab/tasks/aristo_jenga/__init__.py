# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""ARISTO Jenga (``env_cfg``): pull the pinched centre block out of the tower, or push it back into its slot; blind
(proprioception and fingertip touch)."""

import gymnasium as gym

for _mode in ("Pull", "Insert"):
    gym.register(
        id=f"CoDe-Aristo-Jenga-{_mode}",
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.env_cfg:AristoJenga{_mode}EnvCfg",
            "rsl_rl_cfg_entry_point": f"{__name__}.agents:AristoJenga{_mode}PPORunnerCfg",
            "default_agent": "rsl_rl",
        },
    )
