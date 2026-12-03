# -*- coding: utf-8 -*-
"""查: 课程初始位姿 -> IK 到物块中心 -> 实际到位偏差多少。"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np

from envs.vision_env import PiperVisionEnv

env = PiperVisionEnv(seed=0)
env.reset(seed=0)
obj = env.d.xpos[env.obj_body].copy()
q_now = env.d.qpos[env.j_qpos].copy()
print(f"物块 {np.round(obj,4)}")
print(f"reset 后 TCP {np.round(env._ee_pos(),4)}  夹爪 {q_now[6]*1000:.0f} mm")
print(f"reset 后 q = {np.round(q_now[:6],3)}")

R = env._tool_down_R()
q_g = env._ik(obj, R, q_now[:6])
print(f"\nIK 目标 = 物块中心 {np.round(obj,4)}")
print(f"IK 解 q = {np.round(q_g,3)}")
print(f"IK 解处 TCP = {np.round(env._ee_pos(),4)}"
      f"   误差 {np.linalg.norm(env._ee_pos()-obj)*1000:.1f} mm")
print(f"关节变化 max {np.max(np.abs(q_g-q_now[:6])):.3f} rad")

# 用 ctrl 直接压过去, 看实际能到哪
env.d.ctrl[env.act_ids[:6]] = q_g
env.d.ctrl[env.act_ids[6]] = 0.085
for n in (100, 300, 600, 1200):
    while env.steps < n // 20:
        env.step(np.zeros(7))
    print(f"  {n*20} ms 后: TCP {np.round(env._ee_pos(),4)}"
          f"  偏差 {(env._ee_pos()[2]-obj[2])*1000:+.1f} mm"
          f"  q {np.round(env.d.qpos[env.j_qpos[:6]],3)}")
    print(f"       目标 q {np.round(q_g,3)}")
