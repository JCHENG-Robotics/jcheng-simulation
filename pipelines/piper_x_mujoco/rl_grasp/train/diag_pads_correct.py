# -*- coding: utf-8 -*-
"""正确测量盒子垫片的世界包围盒（8 个角点变换）。

对每个垫片 box: 局部 8 个角点 -> geom 世界变换 -> 取 min/max
"""
import itertools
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

pads = [g for g in range(m.ngeom)
        if m.geom_bodyid[g] in (b1, b2) and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]


def world_corners(g):
    c = d.geom_xpos[g]
    R = d.geom_xmat[g].reshape(3, 3)
    h = m.geom_size[g]
    pts = []
    for sx, sy, sz in itertools.product((-1, 1), repeat=3):
        pts.append(c + R @ np.array([sx * h[0], sy * h[1], sz * h[2]]))
    return np.array(pts)


print("=" * 74)
print("盒子的局部定义")
print("=" * 74)
for g in pads[:4]:
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
    print(f"  geom{g} body={bn} pos={np.round(m.geom_pos[g],4)}"
          f" size={np.round(m.geom_size[g],4)} quat={np.round(m.geom_quat[g],3)}")
print(f"  (共 {len(pads)} 个盒子)")

# 放到物块位置并摆一个朝下的姿态
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [0.45, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)

print()
print("=" * 74)
print("臂在初始姿态 (水平) 时, 垫片的世界范围")
print("=" * 74)
for gap in (0.10, 0.05, 0.0):
    d.qpos[gj] = gap
    d.ctrl[gact] = gap
    for _ in range(500):
        mujoco.mj_step(m, d)
    print(f"\n  张开 {gap*1000:3.0f} mm")
    for bn_id, tag in ((b1, "指1"), (b2, "指2")):
        gs = [g for g in pads if m.geom_bodyid[g] == bn_id]
        if not gs:
            continue
        pts = np.concatenate([world_corners(g) for g in gs])
        print(f"    {tag}: y [{pts[:,1].min():+.4f}, {pts[:,1].max():+.4f}]"
              f"  z [{pts[:,2].min():+.4f}, {pts[:,2].max():+.4f}]"
              f"  x [{pts[:,0].min():+.4f}, {pts[:,0].max():+.4f}]")
    print(f"    物块 z [{d.xpos[obj][2]-0.025:.4f}, {d.xpos[obj][2]+0.025:.4f}]"
          f"   x [{d.xpos[obj][0]-0.075:.4f}, {d.xpos[obj][0]+0.075:.4f}]")
