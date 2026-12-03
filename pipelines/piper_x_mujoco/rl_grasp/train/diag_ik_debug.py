# -*- coding: utf-8 -*-
"""调试 6D IK: 打印每次迭代的误差和关节更新。"""
import os
import sys

import mujoco
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C  # noqa

m = mujoco.MjModel.from_xml_path(C.SCENE)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

JN = [f"joint{i}" for i in range(1, 7)]
qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JN])
dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JN])
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))

print("nq =", m.nq, " nv =", m.nv, " nv 与 ada 关系:", dadr)
print("qpos 地址:", qadr)


def frame():
    mid = 0.5 * (d.xpos[b1] + d.xpos[b2])
    R6 = d.xmat[l6].reshape(3, 3)
    return mid, R6


p0, R0 = frame()
print(f"\n初始: 中点 {np.round(p0,4)}   link6 z轴 {np.round(R0[:,2],3)}")

# 单次雅可比测试
mujoco.mj_jacBody(m, d, jp, jr, l6)
print(f"\njacp[:, dadr] =\n{np.round(jp[:3, dadr],3)}")
print(f"jacr[:, dadr] =\n{np.round(jr[:3, dadr],3)}")

# 试着只解位置
target = np.array([0.60, 0.0, 0.50])
q = np.zeros(6)
for it in range(120):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, _ = frame()
    ep = target - mid
    if it % 20 == 0:
        print(f"  it{it:3d}: 中点 {np.round(mid,3)}  误差 {np.linalg.norm(ep)*1000:6.1f} mm  q={np.round(q,2)}")
    mujoco.mj_jacBody(m, d, jp, jr, l6)
    J = jp[:3, dadr] - np.array([[0, -(mid - d.xpos[l6])[2], (mid - d.xpos[l6])[1]],
                                 [(mid - d.xpos[l6])[2], 0, -(mid - d.xpos[l6])[0]],
                                 [-(mid - d.xpos[l6])[1], (mid - d.xpos[l6])[0], 0]]) @ jr[:3, dadr]
    dq = J.T @ np.linalg.solve(J @ J.T + 0.01 * np.eye(3), ep)
    q = np.clip(q + np.clip(dq, -0.2, 0.2), lo, hi)

d.qpos[qadr] = q
mujoco.mj_forward(m, d)
mid, _ = frame()
print(f"\n位置 IK 结束: 中点 {np.round(mid,3)}  目标 {np.round(target,3)}"
      f"  误差 {np.linalg.norm(target-mid)*1000:.1f} mm")
print(f"解得 q = {np.round(q,3)}")
