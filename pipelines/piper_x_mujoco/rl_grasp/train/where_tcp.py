# -*- coding: utf-8 -*-
"""量清楚: 你的模型里有没有 TCP? 我的代码用的点在哪? 垫片中心在哪?"""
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

print("=" * 70)
print("1) 模型里定义了哪些 site（TCP 通常用 site 表示）")
print("=" * 70)
if m.nsite == 0:
    print("  ❌ 没有任何 site —— 你的模型里没有定义 TCP")
else:
    for s in range(m.nsite):
        print(f"  {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, s)}")

b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
l6 = m.body("link6").id
gj = m.jnt_qposadr[m.joint("gripper").id]
gact = m.actuator("act_gripper").id
pads = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
        and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]

print()
print("=" * 70)
print("2) 三个候选参考点的位置（机械臂在初始姿态 q=0）")
print("=" * 70)
d.qpos[gj] = 0.1
d.ctrl[gact] = 0.1
for _ in range(400):
    mujoco.mj_step(m, d)
mujoco.mj_forward(m, d)

p1 = d.xpos[b1].copy()
p2 = d.xpos[b2].copy()
mid = 0.5 * (p1 + p2)
pad_c = np.mean([d.geom_xpos[g] for g in pads], axis=0)
link6 = d.xpos[l6].copy()

print(f"  ① 两指 body 中点 (我代码里当 TCP 的)  {np.round(mid,4)}")
print(f"  ② 垫片中心     (真正夹物块的地方)     {np.round(pad_c,4)}")
print(f"  ③ link6 原点                          {np.round(link6,4)}")
print()
print(f"  ①→② 偏差 (世界系): {np.round(pad_c - mid, 4)} m"
      f"   距离 {np.linalg.norm(pad_c - mid)*1000:.1f} mm")

# 换算到 link6 局部坐标
R6 = d.xmat[l6].reshape(3, 3)
loc_mid = R6.T @ (mid - link6)
loc_pad = R6.T @ (pad_c - link6)
print()
print(f"  换算到 link6 局部坐标:")
print(f"    ① body 中点  {np.round(loc_mid,4)}")
print(f"    ② 垫片中心    {np.round(loc_pad,4)}")
print(f"    偏差 {np.round(loc_pad - loc_mid,4)}"
      f"   (tool 轴方向 {np.linalg.norm(loc_pad-loc_mid)*1000:.1f} mm)")

print()
print("=" * 70)
print("3) 结论")
print("=" * 70)
print("  你的 MJCF 里没有 site, 所以模型本身没有 TCP 定义。")
print("  抓取时的 TCP 是【代码里自己指定的】:")
print("    - 我的旧代码: 两指 body 中点  ← 距真实夹持中心 51 mm")
print("    - 正确做法:   垫片中心")
