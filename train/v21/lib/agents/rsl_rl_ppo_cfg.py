"""rsl_rl PPO configuration for the v5 residual moonwalk policy (rsl-rl-lib 5.5.1, Isaac Lab 3.0 isaaclab_rl).

Asymmetric actor-critic: the actor sees only on-board signals (obs group "policy"), the critic also the privileged
group "critic" (lib/rl_env.py). The actor's output layer is zeroed by tools/train_rl.py, so iteration 0 is exactly
the rule-based gait plus exploration noise.
"""
from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


@configclass
class MoonwalkPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    seed = 42
    device = "cuda:0"
    num_steps_per_env = 32                     # 0.32 s of gait per env per iteration
    max_iterations = 1500
    save_interval = 50
    experiment_name = "moonwalk_v5_residual"
    init_at_random_ep_len = False              # each env has its own gait clock; random hold spreads the phases
    clip_actions = 1.0
    obs_groups = {"actor": ["policy"], "critic": ["critic"]}
    actor = RslRlMLPModelCfg(
        hidden_dims=[256, 128, 64],
        activation="elu",
        obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.25),
    )
    critic = RslRlMLPModelCfg(
        hidden_dims=[512, 256, 128],
        activation="elu",
        obs_normalization=True,
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.002,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=3.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )
