# -*- coding: utf-8 -*-
"""检查: IK 解出的关节角是否超出执行器 ctrlrange 而被截断。"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import vision_config as C  # noqa

import mujoco  # noqa: E402

m = mujoco.MjModel.from_xml_path(C.SCENE)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

JN = [f"joint{i}" for i in range(1, 7)]
qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JN])
dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JN])
acts = [m.actuator(f"act_{j}").id for j in JN]
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
cr = np.array([m.actuator_ctrlrange[a] for a in acts])

print("=" * 70)
print("关节范围 vs 执行器 ctrlrange")
print("=" * 70)
for i, j in enumerate(JN):
    flag = "" if (cr[i][0] <= lo[i] + 1e-6 and cr[i][1] >= hi[i] - 1e-6) else "  ← 截断!"
    print(f"  {j}: 关节 [{lo[i]:+.3f},{hi[i]:+.3f}]  ctrl [{cr[i][0]:+.3f},{cr[i][1]:+.3f}]"
          f"  kp={m.actuator_gainprm[acts[i]][0]:.0f}{flag}")

# 用一个会让 joint2 接近上限的姿态试试
print()
print("=" * 70)
print("测试: 命令 joint2 = 3.3 rad (关节允许, ctrl 不允许)")
print("=" * 70)
q = np.zeros(6)
q[1] = 3.3
d.ctrl[acts] = q
for _ in range(2000):
    d.qfrc_applied[:] = 0.0
    d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
    mujoco.mj_step(m, d)
print(f"  命令 joint2 = {q[1]:.3f}")
print(f"  实际 joint2 = {d.qpos[qadr[1]]:.3f}")
print(f"  执行器力   = {d.actuator_force[acts[1]]:.2f}")
print(f"  ctrlrange 上限 = {cr[1][1]:.3f}")
