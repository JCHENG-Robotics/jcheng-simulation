# -*- coding: utf-8 -*-
"""验证: 把 gripper_link2 的姿态改成正确镜像后, 两片手指是否对齐。

对比三种 link2 姿态下, 两片垫片的世界 z 范围是否重合。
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

BASE = mujoco.MjModel.from_xml_path(C.SCENE)


def measure(m, tag):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    gj = m.jnt_qposadr[m.joint("gripper").id]
    gact = m.actuator("act_gripper").id
    out = {}
    for gap in (0.0, 0.09):
        d.qpos[gj] = gap
        d.ctrl[gact] = gap
        for _ in range(500):
            mujoco.mj_step(m, d)
        res = {}
        for bn in ("gripper_link1", "gripper_link2"):
            b = m.body(bn).id
            g = [i for i in range(m.ngeom) if m.geom_bodyid[i] == b][0]
            mid = m.geom_dataid[g]
            adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
            v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
            Rs = np.zeros(9)
            mujoco.mju_quat2Mat(Rs, m.geom_quat[g])
            vb = v @ Rs.reshape(3, 3).T + m.geom_pos[g]
            R = d.geom_xmat[g].reshape(3, 3)
            w = vb @ R.T + d.geom_xpos[g]
            res[bn] = (w[:, 1].min(), w[:, 1].max(), w[:, 2].min(), w[:, 2].max())
        out[gap] = res
    print(f"\n  [{tag}]")
    for gap, res in out.items():
        a, b = res["gripper_link1"], res["gripper_link2"]
        print(f"    张开 {gap*1000:2.0f}mm:")
        print(f"      指1 y[{a[0]:+.3f},{a[1]:+.3f}] z[{a[2]:+.3f},{a[3]:+.3f}]")
        print(f"      指2 y[{b[0]:+.3f},{b[1]:+.3f}] z[{b[2]:+.3f},{b[3]:+.3f}]")
        dz = abs((a[2] + a[3]) / 2 - (b[2] + b[3]) / 2) * 1000
        print(f"      z 中心差 {dz:.1f} mm  {'✅ 对齐' if dz < 15 else '❌ 错开'}")


measure(BASE, "现状")

# 改 link2 姿态
for yaw_deg, tag in ((0, "link2 = 同 link1"), (180, "link2 = 绕工具轴 180°")):
    spec = mujoco.MjSpec.from_file(C.SCENE)
    b2 = None
    b1 = None
    for b in spec.bodies:
        if b.name == "gripper_link2":
            b2 = b
        if b.name == "gripper_link1":
            b1 = b
    if b2 is None or b1 is None:
        print("找不到 body")
        continue
    if yaw_deg == 0:
        b2.quat = np.array(b1.quat)
    else:
        # 绕父体系 z 转 180°, 再乘 link1 的姿态
        qz = np.array([0.0, 0.0, 0.0, 1.0])
        out = np.zeros(4)
        mujoco.mju_mulQuat(out, qz, np.array(b1.quat))
        b2.quat = out
    try:
        mm = spec.compile()
        measure(mm, tag)
    except Exception as e:
        print(f"  [{tag}] 编译失败: {e}")
