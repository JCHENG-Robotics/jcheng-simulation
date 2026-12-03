# -*- coding: utf-8 -*-
"""检查新增盒子垫片的实际位置：和手指 body、物块的相对关系。"""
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

b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
gact = m.actuator("act_gripper").id
gj = m.jnt_qposadr[m.joint("gripper").id]
oq = m.jnt_qposadr[m.joint("target_free").id]

print("=" * 72)
print("盒子垫片的局部定义 (相对手指 body)")
print("=" * 72)
for g in range(m.ngeom):
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
    if bn not in ("gripper_link1", "gripper_link2"):
        continue
    if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
        continue
    print(f"  {bn}: pos={np.round(m.geom_pos[g],4)}  size={np.round(m.geom_size[g],4)}"
          f"  condim={m.geom_condim[g]} friction={np.round(m.geom_friction[g],4)}")

# 物块放桌子正前
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [0.45, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)

print()
print("=" * 72)
print("张合时垫片的世界位置 (物块在 x=0.45, z=0.405)")
print("=" * 72)
for gap in (0.0, 0.05, 0.10):
    d.qpos[gj] = gap
    d.ctrl[gact] = gap
    for _ in range(500):
        mujoco.mj_step(m, d)
    p1 = d.xpos[b1].copy()
    p2 = d.xpos[b2].copy()
    print(f"\n  张开 {gap*1000:3.0f} mm  (静止在初始姿态, 臂水平指向 +x)")
    print(f"    指1 body {np.round(p1,4)}   指2 body {np.round(p2,4)}"
          f"   间距 {np.linalg.norm(p1-p2)*1000:.1f} mm")
    for g in range(m.ngeom):
        bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
        if bn not in ("gripper_link1", "gripper_link2"):
            continue
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
            continue
        c = d.geom_xpos[g]
        h = m.geom_size[g]
        # 沿世界 y 的内侧面
        inner = c[1] + (h[1] if bn == "gripper_link1" else -h[1])
        print(f"    {bn[-1]} pad geom{g}: 中心({c[0]:.4f},{c[1]:+.4f},{c[2]:.4f})"
              f"  内侧面 y={inner:+.4f}  z∈[{c[2]-h[2]:.4f},{c[2]+h[2]:.4f}]")
