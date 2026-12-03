# -*- coding: utf-8 -*-
"""精确测量: 两片垫片在世界坐标下的真实占位 (闭/半开/全开)。

用 mesh 顶点变换到世界系, 直接算 y/z 方向的范围, 不用 AABB 近似。
"""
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

b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
pad_mesh = {}
for g in range(m.ngeom):
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
    if bn in ("gripper_link1", "gripper_link2") and m.geom_type[g] == 7:
        pad_mesh[bn] = g


def world_verts(g):
    mid = m.geom_dataid[g]
    adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
    Rs = np.zeros(9)
    mujoco.mju_quat2Mat(Rs, m.geom_quat[g])
    # geom 局部 -> body
    vb = v @ Rs.reshape(3, 3).T + m.geom_pos[g]
    # body -> world
    R = d.geom_xmat[g].reshape(3, 3)
    return vb @ R.T + d.geom_xpos[g]


print("=" * 72)
print("垫片真实世界占位 (N=顶点数)")
print("=" * 72)
gj = m.jnt_qposadr[m.joint("gripper").id]
for gap_mm in (0, 30, 60, 90):
    # 用闭环求解, 让 equality 生效
    d.qpos[gj] = gap_mm / 1000.0
    d.ctrl[m.actuator("act_gripper").id] = gap_mm / 1000.0
    for _ in range(400):
        mujoco.mj_step(m, d)
    print(f"\n  张开 {gap_mm} mm:")
    for bn, g in pad_mesh.items():
        w = world_verts(g)
        print(f"    {bn}: y ∈ [{w[:,1].min():+.4f}, {w[:,1].max():+.4f}]"
              f"  z ∈ [{w[:,2].min():+.4f}, {w[:,2].max():+.4f}]"
              f"  x ∈ [{w[:,0].min():+.4f}, {w[:,0].max():+.4f}]")
    w1 = world_verts(pad_mesh["gripper_link1"])
    w2 = world_verts(pad_mesh["gripper_link2"])
    print(f"    -> 两片 y 方向间隙: {w2[:,1].min() - w1[:,1].max():+.4f} m"
          f"  ({(w2[:,1].min() - w1[:,1].max())*1000:+.1f} mm)")
