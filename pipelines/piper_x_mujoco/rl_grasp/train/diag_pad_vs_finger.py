# -*- coding: utf-8 -*-
"""沿工具轴方向, 精确量出: 指尖、手指 body 原点、垫片的位置。

全部换算到 link6 局部坐标系（tool 轴 = link6 的 +z 方向）。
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

l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
gact = m.actuator("act_gripper").id
gj = m.jnt_qposadr[m.joint("gripper").id]

# 让夹爪张开, 稳定
d.qpos[gj] = 0.1
d.ctrl[gact] = 0.1
for _ in range(400):
    mujoco.mj_step(m, d)

R6 = d.xmat[l6].reshape(3, 3)
o6 = d.xpos[l6]


def to_local(p):
    return R6.T @ (p - o6)


def geom_pts_local(g):
    """把 geom 的世界顶点/角点换算到 link6 局部"""
    t = m.geom_type[g]
    R = d.geom_xmat[g].reshape(3, 3)
    c = d.geom_xpos[g]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        h = m.geom_size[g]
        return np.array([to_local(c + R @ (np.array(s)*h))
                         for s in itertools.product((-1, 1), repeat=3)])
    if t == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[adr:adr+num].reshape(-1, 3)
        w = v @ R.T + c
        return np.array([to_local(p) for p in w[::7]])   # 抽样
    r = m.geom_size[g][0]
    return np.array([to_local(c)])


print("=" * 66)
print("沿工具轴 (link6 +z) 的位置关系")
print("=" * 66)
print(f"  工具轴方向 = link6 的 +z 轴 (从手腕指向物块)")

for bn, bid in (("gripper_link1", b1), ("gripper_link2", b2)):
    body_z = to_local(d.xpos[bid])[2]
    pads = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
    meshes = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid
              and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]

    pz = []
    for g in pads:
        pz += list(geom_pts_local(g)[:, 2])
    mz = []
    for g in meshes:
        mz += list(geom_pts_local(g)[:, 2])

    print(f"\n  {bn}:")
    print(f"    body 原点          z = {body_z:.4f}")
    if mz:
        print(f"    手指网格(实体)     z ∈ [{min(mz):.4f}, {max(mz):.4f}]"
              f"   → 指尖在 z = {max(mz):.4f}")
    print(f"    垫片盒子(碰撞)     z ∈ [{min(pz):.4f}, {max(pz):.4f}]"
          f"   中心 {np.mean(pz):.4f}")

# 汇总
pads = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
        and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
allz = []
for g in pads:
    allz += list(geom_pts_local(g)[:, 2])
mid_body_z = 0.5*(to_local(d.xpos[b1])[2] + to_local(d.xpos[b2])[2])
pad_center_z = np.mean(allz)

print()
print("=" * 66)
print("汇总")
print("=" * 66)
print(f"  两指 body 中点     z = {mid_body_z:.4f}")
print(f"  垫片质心           z = {pad_center_z:.4f}")
print(f"  差值               {mid_body_z - pad_center_z:+.4f} m"
      f" = {(mid_body_z - pad_center_z)*1000:+.1f} mm")
