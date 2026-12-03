# -*- coding: utf-8 -*-
"""奖励函数 —— 精确复刻 MJLab 的 manipulation/mdp/rewards.py。

原公式(pytorch, 批量):
    reaching = exp(-||ee - obj||^2 / reaching_std^2)
    bringing = exp(-||target - obj||^2 / bringing_std^2)
    staged_position_reward = reaching * (1 + bringing)
    bring_object_reward    = exp(-||target - obj||^2 / std^2)
    joint_velocity_hinge   = sum(max(|v| - vmax, 0)^2)
"""
import numpy as np


def _sq(a, b):
    """||a - b||^2"""
    d = np.asarray(a, dtype=np.float64) - np.asarray(b, dtype=np.float64)
    return float(d @ d)


def staged_position_reward(ee_pos, obj_pos, target_pos, reaching_std, bringing_std):
    """先接近、再举到目标 —— reaching 是 bringing 的门控。"""
    reaching = np.exp(-_sq(ee_pos, obj_pos) / reaching_std ** 2)
    bringing = np.exp(-_sq(target_pos, obj_pos) / bringing_std ** 2)
    return float(reaching * (1.0 + bringing))


def bring_object_reward(obj_pos, target_pos, std):
    return float(np.exp(-_sq(target_pos, obj_pos) / std ** 2))


def action_rate_penalty(action, prev_action):
    d = np.asarray(action, dtype=np.float64) - np.asarray(prev_action, dtype=np.float64)
    return float(d @ d)


def joint_position_limit_penalty(q, q_lo, q_hi):
    below = np.maximum(q_lo - q, 0.0)
    above = np.maximum(q - q_hi, 0.0)
    return float(np.sum(below ** 2) + np.sum(above ** 2))


def joint_velocity_hinge(qvel, max_vel):
    excess = np.maximum(np.abs(qvel) - max_vel, 0.0)
    return float(np.sum(excess ** 2))


def object_lift_reward(obj_pos, table_z, height_range):
    """物块离桌高度归一化到 [0,1] —— 打破"悬停"局部最优。"""
    h = float(obj_pos[2]) - float(table_z)
    return float(min(max(h / height_range, 0.0), 1.0))
