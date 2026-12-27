# -*- coding: utf-8 -*-
"""PPO (rsl_rl) configuration for the micro wheeled-leg balancing task."""

from __future__ import annotations

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg


@configclass
class MicroWheeledLegPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env: int = 32
    max_iterations: int = 1500
    save_interval: int = 100
    experiment_name: str = "micro_wheeled_leg"
    empirical_normalization: bool = False
    # the env returns {"policy": obs}; the same group feeds actor and critic
    obs_groups: dict[str, list[str]] = {"policy": ["policy"], "critic": ["policy"]}

    policy: RslRlPpoActorCriticCfg = RslRlPpoActorCriticCfg(
        init_noise_std=0.8,
        actor_obs_normalization=True,
        critic_obs_normalization=True,
        actor_hidden_dims=[256, 128, 64],
        critic_hidden_dims=[256, 128, 64],
        activation="elu",
    )

    algorithm: RslRlPpoAlgorithmCfg = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.005,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )
