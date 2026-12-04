# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""PPO for the ARISTO Jenga tasks: the finger walk's settings (asymmetric critic, adaptive learning rate), larger
nets for a 14-dimensional action, a checkpoint every 50 iterations."""

from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


@configclass
class AristoJengaPullPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 32
    max_iterations = 600
    save_interval = 50
    experiment_name = "aristo_jenga_pull"
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    actor = RslRlMLPModelCfg(
        hidden_dims=[512, 256, 128], activation="elu", obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.HeteroscedasticGaussianDistributionCfg(
            init_std=0.3, std_type="log", std_range=(0.001, 1.0)),
    )  # fmt: skip
    critic = RslRlMLPModelCfg(hidden_dims=[512, 256, 128], activation="elu", obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0, use_clipped_value_loss=True, normalize_advantage_per_mini_batch=False, clip_param=0.2,
        entropy_coef=0.002, num_learning_epochs=5, num_mini_batches=4, learning_rate=3.0e-4, schedule="adaptive",
        gamma=0.99, lam=0.95, desired_kl=0.01, max_grad_norm=1.0,
    )  # fmt: skip


@configclass
class AristoJengaInsertPPORunnerCfg(AristoJengaPullPPORunnerCfg):
    experiment_name = "aristo_jenga_insert"
