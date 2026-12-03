# -*- coding: utf-8 -*-
"""最小测试: 空中闭爪能不能合上？"""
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
gi = env.j_qpos[6]
print("reset 夹爪 %.1f mm   cmd %.1f mm" % (env.d.qpos[gi] * 1000, env.q_cmd[6] * 1000))
print("手指:", env.d.qpos[env.m.jnt_qposadr[env.m.joint('gripper_joint1').id]] * 1000,
      env.d.qpos[env.m.jnt_qposadr[env.m.joint('gripper_joint2').id]] * 1000)
print()
for k in range(12):
    a = np.zeros(7)
    a[6] = -1.0
    env.step(a)
    print(f"  步{k+1:2d}: 夹爪 {env.d.qpos[gi]*1000:6.1f} mm"
          f"  cmd {env.q_cmd[6]*1000:6.1f}"
          f"  指1 {env.d.qpos[env.m.jnt_qposadr[env.m.joint('gripper_joint1').id]]*1000:6.1f}"
          f"  执行器力 {env.d.actuator_force[env.act_ids[6]]:6.1f}")
