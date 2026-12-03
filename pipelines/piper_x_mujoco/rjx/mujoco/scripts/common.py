#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""view / render 共用: 按关节名设置机械臂姿态（支持单臂 / 双臂 _R 后缀）。"""

import numpy as np
import mujoco

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def _jid(m, name):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)


def _aid(m, name):
    return mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, name)


def arm_suffixes(m):
    """返回场景里存在的机械臂后缀, 例如 ["", "_R"]。"""
    return [s for s in ("", "_R", "_R2") if _jid(m, "joint1" + s) >= 0]


def set_pose(m, d, arm, grip):
    """arm: 6 个关节角(rad); grip: 夹爪开度(m)。作用于场景里所有机械臂。"""
    for suf in arm_suffixes(m):
        for i, nm in enumerate(ARM_JOINTS):
            j = _jid(m, nm + suf)
            if j >= 0:
                d.qpos[m.jnt_qposadr[j]] = arm[i]
            a = _aid(m, "act_" + nm + suf)
            if a >= 0:
                d.ctrl[a] = arm[i]

        j = _jid(m, "gripper" + suf)
        if j >= 0:
            d.qpos[m.jnt_qposadr[j]] = grip
        for nm, val in (("gripper_joint1", 0.5 * grip), ("gripper_joint2", -0.5 * grip)):
            j = _jid(m, nm + suf)
            if j >= 0:
                d.qpos[m.jnt_qposadr[j]] = val
        a = _aid(m, "act_gripper" + suf)
        if a >= 0:
            d.ctrl[a] = grip


def mat2quat(R):
    """3x3 旋转矩阵 -> 四元数 (w, x, y, z)。"""
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q, dtype=float)
    return q / np.linalg.norm(q)
