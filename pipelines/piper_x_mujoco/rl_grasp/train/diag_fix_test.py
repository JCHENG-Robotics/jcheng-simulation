# -*- coding: utf-8 -*-
"""验证修复方案: link2 姿态 = link1 + equality 乘数 +0.5。

期望: 两片垫片 z 对齐, y 方向朝相反方向分开。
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


def build(mult):
    spec = mujoco.MjSpec.from_file(C.SCENE)
    b1 = b2 = None
    for b in spec.bodies:
        if b.name == "gripper_link1":
            b1 = b
        elif b.name == "gripper_link2":
            b2 = b
    b2.quat = np.array(b1.quat)
    # 改 equality 的 polycoef: [offset, mult, 0,0,0]
    for e in spec.equalities:
        n1 = getattr(e, "obj1", "")
        n2 = getattr(e, "obj2", "")
        try:
            nm1 = e.name1 if hasattr(e, "name1") else ""
        except Exception:
            nm1 = ""
        d = np.array(e.data)
        if abs(d[1] + 0.5) < 1e-6:         # 原本 -0.5 的那条
            d[1] = mult
            e.data = d
    return spec.compile()


def measure(m, tag):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    gj = m.jnt_qposadr[m.joint("gripper").id]
    gact = m.actuator("act_gripper").id
    print(f"\n  [{tag}]")
    for gap in (0.0, 0.045, 0.09):
        d.qpos[gj] = gap
        d.ctrl[gact] = gap
        for _ in range(600):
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
        a, b = res["gripper_link1"], res["gripper_link2"]
        dz = abs((a[2] + a[3]) / 2 - (b[2] + b[3]) / 2) * 1000
        gap_y = (b[0] - a[1]) * 1000
        print(f"    张开 {gap*1000:4.0f}mm: 指1 y[{a[0]:+.3f},{a[1]:+.3f}]"
              f"  指2 y[{b[0]:+.3f},{b[1]:+.3f}]  z差 {dz:5.1f}mm  间隙 {gap_y:+6.1f}mm"
              f"  {'✅' if dz < 15 else '❌'}")


for mult in (-0.5, 0.5):
    try:
        measure(build(mult), f"equality 乘数 {mult:+.1f}, link2 姿态 = link1")
    except Exception as e:
        print(f"  乘数 {mult} 失败: {e}")
