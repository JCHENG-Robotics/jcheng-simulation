# -*- coding: utf-8 -*-
"""测试: 提高执行器 kp (内存覆盖) 能否让手臂稳住目标姿态。"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np
import mujoco

from envs.vision_env import PiperVisionEnv

env = PiperVisionEnv(seed=0)
m, d = env.m, env.d
env.reset(seed=0)
obj = d.xpos[env.obj_body].copy()
q_g = env._ik(obj, env._tool_down_R(), d.qpos[env.j_qpos[:6]])
print("当前 kp:", [round(m.actuator_gainprm[a][0], 1) for a in env.act_ids])
print("目标 q:", np.round(q_g, 3))

for kp in (80, 200, 400, 800):
    for i, a in enumerate(env.act_ids[:6]):
        m.actuator_gainprm[a][0] = kp
        m.actuator_biasprm[a][1] = -kp
    d.qpos[env.j_qpos[:6]] = q_g
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    d.ctrl[env.act_ids[:6]] = q_g
    for _ in range(300):
        d.qfrc_applied[:] = 0.0
        mujoco.mj_step(m, d)
    err = d.qpos[env.j_qpos[:6]] - q_g
    tcp = env._ee_pos()
    print(f"kp={kp:4d}: 关节误差 max {np.degrees(np.max(np.abs(err))):5.1f}°"
          f"  TCP z {tcp[2]:.4f}  偏差 {(tcp[2]-obj[2])*1000:+6.1f} mm"
          f"  距物块 {np.linalg.norm(tcp-obj)*1000:5.1f} mm")
