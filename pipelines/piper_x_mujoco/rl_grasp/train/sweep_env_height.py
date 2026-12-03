# -*- coding: utf-8 -*-
"""扫描抓取高度（相对物块中心 +dz），找出既夹得住又不卡手指的高度。"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np

from envs.vision_env import PiperVisionEnv


def servo_to(env, q_target, grip, max_steps=400, tol=0.015, settle=10):
    for t in range(max_steps):
        q_now = env.d.qpos[env.j_qpos].copy()
        err = q_target[:6] - q_now[:6]
        a = np.zeros(7)
        a[:6] = np.clip(err / env.scale[:6], -0.25, 0.25)
        a[6] = np.clip((grip - q_now[6]) / env.scale[6], -0.25, 0.25)
        obs, r, term, trunc, info = env.step(a)
        if term:
            return "terminated", t
        if np.max(np.abs(err)) < tol:
            break
    for _ in range(settle):
        env.step(np.zeros(7))
    return "ok", t


def trial(dz):
    env = PiperVisionEnv(seed=0)
    env.reset(seed=0)
    obj = env.d.xpos[env.obj_body].copy()
    R = env._tool_down_R()

    q_g = env._ik(obj + np.array([0, 0, dz]), R, env.d.qpos[env.j_qpos[:6]])
    if q_g is None:
        return dz, "IK失败", None, None, None, None
    why, t = servo_to(env, np.concatenate([q_g, [0.085]]), 0.085)
    tcp = env._ee_pos()
    c_before = env._finger_contacts()

    # 闭爪
    for _ in range(120):
        a = np.zeros(7)
        a[6] = -0.25
        o, r, term, trunc, info = env.step(a)
        if term:
            break
    gap = env.d.qpos[env.j_qpos[6]] * 1000
    c_after = env._finger_contacts()

    # 抬起（用抓取解当前值, 收敛更稳）
    q_l = env._ik(obj + np.array([0, 0, 0.14]), R, q_g)
    if q_l is None:
        q_l = env._ik(obj + np.array([0, 0, 0.10]), R, q_g)
    lift = 0.0
    if q_l is not None:
        servo_to(env, np.concatenate([q_l, [0.0]]), 0.0)
        lift = (env.d.xpos[env.obj_body][2] - obj[2]) * 1000
    else:
        why += "/抬起IK失败"
    return dz, why, tcp[2] - obj[2], gap, c_after, lift


print(f"{'dz':>6}{'状态':>12}{'TCP偏差':>10}{'夹爪mm':>9}{'接触':>10}{'抬升mm':>10}")
for dz in (0.000, 0.010, 0.020, 0.030, 0.040):
    dz, why, dzz, gap, c, lift = trial(dz)
    print(f"{dz*1000:6.0f}{why:>12}"
          f"{(dzz*1000 if dzz is not None else 0):10.1f}"
          f"{(gap if gap is not None else 0):9.1f}"
          f"{str(c):>10}"
          f"{(lift if lift is not None else 0):10.1f}")
