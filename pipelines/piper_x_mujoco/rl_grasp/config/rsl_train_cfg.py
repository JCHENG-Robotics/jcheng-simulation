# -*- coding: utf-8 -*-
"""RSL-RL 训练配置 (对齐 mjlab 的 PPO 超参)。

结构由 rsl_rl.algorithms.PPO.construct_algorithm 决定:
    cfg["algorithm"] -> PPO 参数
    cfg["actor"]     -> CNNModel 参数
    cfg["critic"]    -> MLPModel 参数
    cfg["obs_groups"]-> 观测组 -> 网络映射
    cfg["num_steps_per_env"]
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RUNS = os.path.join(ROOT, "runs")

TRAIN_CFG = {
    # ---- 算法 (mjlab: 5 epochs, 4 minibatch, lr 1e-3, ent 0.005) ----
    "algorithm": {
        "class_name": "PPO",
        "num_learning_epochs": 5,
        "num_mini_batches": 4,
        "learning_rate": 1e-3,
        "schedule": "adaptive",        # 按 KL 自适应调学习率
        "desired_kl": 0.01,
        "gamma": 0.99,
        "lam": 0.95,
        "clip_param": 0.2,
        "entropy_coef": 0.005,
        "value_loss_coef": 1.0,
        "max_grad_norm": 1.0,
        "use_clipped_value_loss": True,
        "share_cnn_encoders": False,
    },

    # ---- actor: CNN(图像) + MLP(本体感知) ----
    "actor": {
        "class_name": "agents.ss_model:SpatialSoftmaxCNNModel",
        "hidden_dims": [256, 128, 64],
        "activation": "elu",
        "obs_normalization": True,
        "distribution_cfg": {
            "class_name": "GaussianDistribution",
            "init_std": 1.0,
            "std_type": "scalar",
        },
        "cnn_cfg": {
            "output_channels": [16, 32],
            "kernel_size": [5, 3],
            "stride": [2, 2],
            "activation": "elu",
            "temperature": 1.0,
        },
    },

    # ---- critic: MLP(特权状态) ----
    "critic": {
        "class_name": "MLPModel",
        "hidden_dims": [256, 128, 64],
        "activation": "elu",
        "obs_normalization": True,
    },

    # ---- 观测组映射 (mjlab: actor=camera+proprio, critic=privileged) ----
    "obs_groups": {
        "actor": ["actor", "camera"],
        "critic": ["critic"],
    },

    "num_steps_per_env": 24,
    "save_interval": 100,
    "empirical_normalization": False,
    "torch_compile_mode": None,
    "multi_gpu": None,
    "seed": 0,
}
