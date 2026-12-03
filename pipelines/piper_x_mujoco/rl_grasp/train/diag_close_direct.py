# -*- coding: utf-8 -*-
"""直接实验: 瞬移到抓取姿态 -> 逐步闭合 -> 记录接触与物块位置。

不经过插值/运动, 排除"接近过程中把物块碰跑"的可能。
"""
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
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
acts = [m.actuator(f"act_{j}").id for j in JN]
gact = m.actuator("act_gripper").id
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
oq = m.jnt_qposadr[m.joint("target_free").id]
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
# 只统计"参与碰撞"的手指 geom
fg = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
      and m.geom_contype[g] != 0 and m.geom_conaffinity[g] != 0}
og = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
print(f"参碰的手指 geom: {len(fg)} 个, 物块 geom: {len(og)} 个")


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0.0])
    x -= z * (z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p, R, q0, iters=400, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        ep = p - mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2,1]-Re[1,2], Re[0,2]-Re[2,0], Re[1,0]-Re[0,1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr],
                       w * jr[:3, dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2*np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


Rt = R_tgt()
X = 0.45

for gz in (0.365, 0.375, 0.385, 0.395):
    mujoco.mj_resetData(m, d)
    d.qpos[oq:oq+3] = [X, 0.0, 0.405]
    d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    for _ in range(200):
        mujoco.mj_step(m, d)
    o_before = d.xpos[obj].copy()

    # 张开 + 瞬移到姿态
    d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = 0.1
    q = ik6(np.array([X, 0.0, gz]), Rt, np.zeros(6))
    mujoco.mj_forward(m, d)
    for _ in range(150):
        d.ctrl[acts] = q
        d.ctrl[gact] = 0.1
        mujoco.mj_step(m, d)
    o_open = d.xpos[obj].copy()
    nc_open = sum(1 for i in range(d.ncon)
                  if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
                  and ({d.contact[i].geom1, d.contact[i].geom2} & og))

    print(f"\n目标 z={gz*1000:.0f}: 物块 {np.round(o_before,3)} -> {np.round(o_open,3)}"
          f"  (移动 {np.linalg.norm(o_open-o_before)*1000:.1f} mm)  张开时接触 {nc_open}")

    # 逐步闭合
    for gcmd in (0.09, 0.08, 0.07, 0.06, 0.05, 0.04, 0.03, 0.02, 0.01, 0.0):
        d.ctrl[acts] = q
        d.ctrl[gact] = gcmd
        for _ in range(120):
            d.qfrc_applied[:] = 0.0
            d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
            mujoco.mj_step(m, d)
        sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
        nc = sum(1 for i in range(d.ncon)
                 if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
                 and ({d.contact[i].geom1, d.contact[i].geom2} & og))
        if nc or gcmd in (0.05, 0.0):
            print(f"    闭合 {gcmd*1000:3.0f} mm: 指间距 {sp:5.1f}  接触 {nc}"
                  f"  物块 z {d.xpos[obj][2]*1000:.1f}")
