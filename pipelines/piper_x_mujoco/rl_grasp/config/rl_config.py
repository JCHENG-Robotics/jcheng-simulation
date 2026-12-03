# -*- coding: utf-8 -*-
"""RL 抓取项目的全部参数 —— 改这里，不改代码。

设计参考 MJLab 的 lift_cube 任务（mujocolab/mjlab）：
    src/mjlab/tasks/manipulation/lift_cube_env_cfg.py
    src/mjlab/tasks/manipulation/mdp/rewards.py
"""
import os

# ---------------------------------------------------------------- 路径
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                      # rl_grasp/
SCENE = os.path.abspath(os.path.join(ROOT, "..", "mujoco", "scenes", "table_grasp.xml"))
RUNS = os.path.join(ROOT, "runs")

# ---------------------------------------------------------------- 环境
ENV = {
    # 控制频率: MJLab = 200 Hz 物理 x decimation 4 = 50 Hz
    "control_hz": 50.0,
    "episode_s": 20.0,

    # 训练哪只臂: "left" -> joint1..joint6 / gripper
    #             "right" -> joint1_R..joint6_R / gripper_R
    "arm": "left",

    # 动作缩放(每步关节增量上限, rad 或 m), 参考 MJLab 的 per-joint scale
    "scale_j1_3": 0.30,
    "scale_j4_6": 0.50,
    "scale_gripper": 0.03,

    # 物块初始位姿随机范围(世界坐标, m); 圆柱横躺, 半径 0.025
    "obj_x": (0.60, 0.70),
    "obj_y": (-0.05, 0.05),
    "obj_yaw": (-3.1416, 3.1416),        # 绕 z 随机朝向

    # 举升目标点(世界坐标): 桌面 0.38 + 0.17
    "target": (0.65, 0.0, 0.55),

    # 终止阈值
    "ee_ground_force": 10.0,             # 末端撞桌/撞地, 力 > 此值(N)则终止

    # 观测噪声(同 MJLab)
    "noise_joint_pos": 0.01,
    "noise_joint_vel": 1.5,
    "noise_rel": 0.01,
}

# ---------------------------------------------------------------- 奖励
REWARD = {
    # r = w_lift * reaching * (1 + bringing) + w_precise * precise + 惩罚项
    "w_lift": 1.0,
    "reaching_std": 0.2,                 # exp(-||ee-obj||^2 / std^2)
    "bringing_std": 0.3,                 # exp(-||target-obj||^2 / std^2)

    "w_precise": 1.0,
    "precise_std": 0.05,

    # 抬升引导(我们环境专用, MJLab 没有): 物块离桌高度比/0.15, 上限 1
    # 目的: 打破"悬停在物块上方"的局部最优
    "w_height": 1.0,
    "height_range": 0.15,

    "w_action_rate": -0.01,              # -w * ||a - a_prev||^2
    "w_joint_limits": -10.0,             # -w * 超限幅度^2
    "w_vel_hinge": -0.01,                # -w * sum(max(|v|-vmax,0)^2)
    "vel_max": 0.5,

    # 成功判据(仅用于评测统计, 不参与训练奖励)
    "success_dist": 0.05,                # ||obj - target|| < 此值 视为成功
}

# ---------------------------------------------------------------- 接触求解
# MuJoCo 默认 solref=0.02 太软, 夹持时会蠕变(实测 2.4 秒滑 9mm)。
# 调硬到 0.002 后滑移降到 1.5mm。
CONTACT = {
    "enabled": True,
    "solref": 0.002,       # 接触时间常数(s), 越小越硬
    "solimp": (0.95, 0.99, 0.001),   # 阻尼/刚度/宽度
}

# ---------------------------------------------------------------- 域随机化
DR = {
    # 指尖摩擦三项(MJLab: 启动时随机一次)
    "friction_slide": (0.3, 1.5),
    "friction_spin": (1e-4, 2e-2),
    "friction_roll": (1e-5, 5e-3),
    "enabled": True,
}

# ---------------------------------------------------------------- PPO
PPO = {
    "n_envs": 32,
    "total_steps": 20_000_000,
    "n_steps": 512,                      # 每个环境每次采样步数
    "batch_size": 4096,
    "n_epochs": 10,
    "gamma": 0.99,
    "gae_lambda": 0.95,
    "clip_range": 0.2,
    "ent_coef": 0.001,
    "learning_rate": 1e-4,
    "max_grad_norm": 1.0,
    "net_arch": [256, 256, 128],
    "seed": 0,
}
