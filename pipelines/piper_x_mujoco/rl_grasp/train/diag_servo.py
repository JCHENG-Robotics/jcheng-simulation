# -*- coding: utf-8 -*-
"""逐步追踪: reset -> IK -> 前 5 个动作步的 q / ctrl / TCP 变化。"""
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
print(f"物块 {np.round(obj,4)}")
print(f"reset TCP {np.round(env._ee_pos(),4)}  q {np.round(env.d.qpos[env.j_qpos],3)}")

R = env._tool_down_R()
q_g = env._ik(obj, R, env.d.qpos[env.j_qpos[:6]])
print(f"IK 返回 q {np.round(q_g,3)}")
print(f"IK 之后 d.qpos {np.round(env.d.qpos[env.j_qpos],3)}")
print(f"IK 之后 TCP {np.round(env._ee_pos(),4)}  (应为物块中心)")

q_target = np.concatenate([q_g, [0.085]])
for t in range(4):
    q_now = env.d.qpos[env.j_qpos].copy()
    err = q_target[:6] - q_now[:6]
    a = np.zeros(7)
    a[:6] = np.clip(err / env.scale[:6], -1.0, 1.0)
    print(f"\n步 {t}: q_now {np.round(q_now[:6],3)}  err {np.round(err,3)}  a {np.round(a[:6],2)}")
    obs, r, term, trunc, info = env.step(a)
    print(f"  step 后 ctrl {np.round(env.d.ctrl[env.act_ids[:6]],3)}")
    print(f"  step 后 q {np.round(env.d.qpos[env.j_qpos[:6]],3)}")
    print(f"  step 后 TCP {np.round(env._ee_pos(),4)}  rew {r:+.2f}  term {term}")
