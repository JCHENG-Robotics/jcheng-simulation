# -*- coding: utf-8 -*-
"""观测分组 / 视觉 / PPO 配置 —— 对齐 mjlab 的架构。

mjlab 的做法(piper_mjlab/rl.py):
    obs_groups = {"actor": ("actor", "camera"), "critic": ("critic",)}
    actor  = SpatialSoftmaxCNNModel(CNN + MLP)
    critic = MLPModel(特权状态)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SCENE = os.path.abspath(os.path.join(ROOT, "..", "mujoco", "scenes", "table_grasp.xml"))
RUNS = os.path.join(ROOT, "runs")

# ---------------------------------------------------------------- 环境
ENV = {
    "control_hz": 50.0,
    "episode_s": 6.0,              # 300 步 (mjlab 是 20 s, 我们任务短一些)
    "arm": "left",

    "scale_j1_3": 0.30,
    "scale_j4_6": 0.50,
    "scale_gripper": 0.03,

    # 物块初始位姿
    "obj_x": (0.42, 0.52),
    "obj_y": (-0.05, 0.05),
    "obj_yaw": (-0.20, 0.20),      # 先小范围, 学稳后再放开到 ±π

    # 课程学习阶段:
    #   1 = 目标在物块正上方 12 cm  (只要抓住举起就成功)
    #   2 = 目标偏 6 cm + 12 cm 高 (学会小幅搬运)
    #   3 = 固定目标点 (完整任务)
    "stage": 1,
    "target": (0.45, 0.0, 0.55),      # 仅 stage 3 使用
    "stage_targets": {
        1: {"offset": (0.0, 0.0, 0.12)},
        2: {"offset": (0.06, 0.04, 0.12)},
        3: {"fixed": (0.45, 0.0, 0.55)},
    },

    # 撞桌终止阈值: 物体半径 25 mm, 垫片夹中段时指尖必然轻触桌面
    # (专家抓取的实测接触力 ~150 N, 所以阈值要放宽)
    # 指尖必然轻触桌面(物体半径25mm), 所以只在极端碰撞时终止
    "ee_ground_force": 5000.0,
    # 重力补偿(真机控制器内置): 不加则手臂有 ~11 mm 稳态偏差, 抬升时物块易滑脱
    "gravity_comp": False,

    # 课程学习: reset 时把手臂摆到物块上方 (0=不启用, 1=完全启用)
    "curriculum_start": 1.0,       # 起始难度系数
    "curriculum_end": 1.0,         # 结束时 (1.0 = 一直用简单初始姿态)
    "pre_grasp_height": 0.12,      # 物块中心上方多少米
    "pre_grasp_jitter": 0.02,      # 初始关节角随机扰动 (rad)

    # 观测噪声 (mjlab: joint_pos ±0.01, joint_vel ±1.5, rel ±0.01)
    "noise_joint_pos": 0.01,
    "noise_joint_vel": 1.5,
    "noise_rel": 0.01,
}

# ---------------------------------------------------------------- 相机
CAMERA = {
    "name": "main_cam",
    "width": 128,
    "height": 128,
    "frame_stack": 2,              # 堆叠 2 帧, 能看出运动
}

# ---------------------------------------------------------------- 观测分组
# actor:   本体感知            (21 维)
# camera : RGB 图像            (3*H*W, 叠 frame_stack 帧)
# critic : 本体感知 + 特权状态  (33 维)
OBS = {
    "actor": ["joint_pos", "joint_vel", "last_action"],
    "critic": ["joint_pos", "joint_vel", "last_action",
               "ee_to_obj", "obj_to_goal", "obj_axis", "obj_height"],
    "vision": ["rgb"],
}

# ---------------------------------------------------------------- 奖励
REWARD = {
    "w_lift": 1.5,
    "reaching_std": 0.20,
    "bringing_std": 0.15,
    "w_precise": 1.5,
    "precise_std": 0.05,
    "w_height": 0.6,
    "height_range": 0.15,
    # 对齐: 惩罚 闭合轴 与 圆柱轴 的平行度
    "w_align": 0.5,
    # 姿态: 奖励 工具轴朝下 (从上方扣住)
    "w_orient": 0.4,
    # 抓取: 两指都接触物块且有夹紧力
    "w_grasp": 3.0,
    "grasp_min_height": 0.03,
    "grasp_full_height": 0.11,
    "height_gate_std": 10.0,
    "grasp_close_max": 0.075,      # 夹爪开口小于此值视为"夹紧" (正常 0.09)
    "w_action_rate": -0.01,
    "w_joint_limits": -10.0,
    "w_vel_hinge": -0.01,
    "vel_max": 0.5,
    "success_dist": 0.05,
}

# ---------------------------------------------------------------- 接触
CONTACT = {
    "enabled": True,
    "solref": 0.002,
    "solimp": (0.95, 0.99, 0.001),
}

# ---------------------------------------------------------------- PPO (mjlab 参数)
PPO = {
    "n_envs": 64,                  # mjlab vision 用 64
    "n_steps": 24,                 # 每次迭代每个环境采 24 步
    "n_epochs": 5,
    "n_minibatches": 4,
    "gamma": 0.99,
    "gae_lambda": 0.95,
    "clip_range": 0.2,
    "ent_coef": 0.005,
    "learning_rate": 1e-3,
    "max_grad_norm": 1.0,
    "value_loss_coef": 1.0,
    "hidden_dims": (256, 128, 64),
    "cnn_out_channels": (16, 32),
    "cnn_kernel": (5, 3),
    "cnn_stride": (2, 2),
    "init_std": 1.0,
    "max_iterations": 3000,
    "save_interval": 100,
    "seed": 0,
}

# 组 -> 网络映射 (mjlab 的 obs_groups)
OBS_GROUPS = {
    "actor": ("actor", "camera"),
    "critic": ("critic",),
}
