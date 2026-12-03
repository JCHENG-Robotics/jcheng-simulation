# -*- coding: utf-8 -*-
"""正确的世界坐标测量。

两种写法对比:
  错误: world = geom_xmat @ (mesh_vert @ Rs.T + geom_pos) + geom_xpos   (旋转用了两次)
  正确: world = geom_xmat @ mesh_vert + geom_xpos                       (geom 的世界变换)
"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C  # noqa

m = mujoco.MjModel.from_xml_path(C.SCENE)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

gj = m.jnt_qposadr[m.joint("gripper").id]
gact = m.actuator("act_gripper").id


def verts_world(g, correct=True):
    mid = m.geom_dataid[g]
    adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
    R = d.geom_xmat[g].reshape(3, 3)
    if correct:
        return v @ R.T + d.geom_xpos[g]
    Rs = np.zeros(9)
    mujoco.mju_quat2Mat(Rs, m.geom_quat[g])
    vb = v @ Rs.reshape(3, 3).T + m.geom_pos[g]
    return vb @ R.T + d.geom_xpos[g]


for gap in (0.0, 0.045, 0.09):
    d.qpos[gj] = gap
    d.ctrl[gact] = gap
    for _ in range(600):
        mujoco.mj_step(m, d)
    print(f"\n张开 {gap*1000:4.0f} mm:")
    for tag, correct in (("错误写法", False), ("正确写法", True)):
        print(f"  {tag}:")
        res = {}
        for bn in ("gripper_link1", "gripper_link2"):
            b = m.body(bn).id
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] == b][0]
            w = verts_world(g, correct)
            res[bn] = w
            print(f"    {bn}: y [{w[:,1].min():+.4f}, {w[:,1].max():+.4f}]"
                  f"  z [{w[:,2].min():+.4f}, {w[:,2].max():+.4f}]")
        a, b = res["gripper_link1"], res["gripper_link2"]
        dz = abs((a[:,2].mean()) - (b[:,2].mean())) * 1000
        print(f"    -> z 中心差 {dz:.1f} mm")
