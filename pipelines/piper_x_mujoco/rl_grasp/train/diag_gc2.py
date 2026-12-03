# -*- coding: utf-8 -*-
"""最小测试: 目标姿态下, 开/关重力补偿, 关节怎么动。"""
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
print("目标 q:", np.round(q_g, 3))
print("bias:", np.round(d.qfrc_bias[env.j_dof[:6]], 2))

for comp in (False, True):
    d.qpos[env.j_qpos[:6]] = q_g
    d.qvel[:] = 0.0
    mujoco.mj_forward(m, d)
    d.ctrl[env.act_ids[:6]] = q_g
    print(f"\n补偿={'开' if comp else '关'}  起始 TCP {np.round(env._ee_pos(),4)}")
    for k in range(100):
        d.qfrc_applied[:] = 0.0
        if comp:
            d.qfrc_applied[env.j_dof[:6]] = d.qfrc_bias[env.j_dof[:6]]
        mujoco.mj_step(m, d)
        if k in (0, 4, 19, 49, 99):
            print(f"  步{k+1:3d}: q2 {d.qpos[env.j_qpos[1]]:.3f}"
                  f"  q3 {d.qpos[env.j_qpos[2]]:.3f}"
                  f"  TCP z {env._ee_pos()[2]:.4f}"
                  f"  力 q2 {d.actuator_force[env.act_ids[1]]:.1f}")
