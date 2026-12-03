# -*- coding: utf-8 -*-
"""dz=0, 缓慢闭爪 + 缓慢抬升, 看能否带走物块。"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np
from envs.vision_env import PiperVisionEnv


def servo(env, q_target, grip, amax=0.06, max_steps=600, tol=0.01):
    for t in range(max_steps):
        q_now = env.d.qpos[env.j_qpos].copy()
        a = np.zeros(7)
        a[:6] = np.clip((q_target[:6] - q_now[:6]) / env.scale[:6], -amax, amax)
        a[6] = np.clip((grip - q_now[6]) / env.scale[6], -amax, amax)
        o, r, term, trunc, info = env.step(a)
        if term:
            return "terminated", t
        if np.max(np.abs(q_target[:6] - q_now[:6])) < tol:
            break
    return "ok", t


for amax in (0.06, 0.15, 0.30):
    env = PiperVisionEnv(seed=0)
    env.reset(seed=0)
    obj = env.d.xpos[env.obj_body].copy()
    R = env._tool_down_R()
    q_g = env._ik(obj, R, env.d.qpos[env.j_qpos[:6]])
    servo(env, np.concatenate([q_g, [0.085]]), 0.085, amax=0.15)
    servo(env, np.concatenate([q_g, [0.0]]), 0.0, amax=0.06, max_steps=200)
    gap = env.d.qpos[env.j_qpos[6]] * 1000
    c = env._finger_contacts()
    q_l = env._ik(obj + np.array([0, 0, 0.14]), R, q_g)
    why, t = servo(env, np.concatenate([q_l, [0.0]]), 0.0, amax=amax, max_steps=600)
    lift = (env.d.xpos[env.obj_body][2] - obj[2]) * 1000
    print(f"抬升速率 {amax:4.2f}: {why} ({t} 步)  夹爪 {gap:.1f} mm  接触 {c}"
          f"  抬升 {lift:+.1f} mm  {'OK' if lift > 60 else ''}")
