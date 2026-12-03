# -*- coding: utf-8 -*-
"""抓取姿态下, 张开时两片垫片沿哪个世界方向分开？

如果分开方向是 x（沿圆柱轴），说明 IK 没约束绕工具轴的旋转 -> 夹持方向错。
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

JN = [f"joint{i}" for i in range(1, 7)]
qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JN])
dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JN])
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
gact = m.actuator("act_gripper").id
gj = m.jnt_qposadr[m.joint("gripper").id]
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
pad = {bn: [g for g in range(m.ngeom)
            if m.geom_bodyid[g] == m.body(bn).id
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
       for bn in ("gripper_link1", "gripper_link2")}


def centroid(gs):
    return np.mean([d.geom_xpos[g] for g in gs], axis=0)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5*(d.xpos[b1]+d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def ik6(p, R, q0, iters=400, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        ep = p - mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re)-1)/2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2,1]-Re[1,2], Re[0,2]-Re[2,0], Re[1,0]-Re[0,1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3,dadr]-skew(mid-d.xpos[l6]) @ jr[:3,dadr], w*jr[:3,dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T+lam**2*np.eye(6), err)
        q = np.clip(q+np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0.0])
    x -= z*(z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


RNG = np.random.default_rng(0)


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(5)]:
        q = ik6(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        dp = np.linalg.norm(p-mid)
        Re = R @ Rn.T
        da = np.degrees(np.arccos(np.clip((np.trace(Re)-1)/2, -1, 1)))
        sc = dp + 0.001*da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


Rt = R_tgt()
q, err, da = ik_multi(np.array([0.45, 0.0, 0.405]), Rt, np.zeros(6))
print(f"IK: 位置残差 {err*1000:.1f} mm, 姿态残差 {da:.1f}°")

for gap in (0.10, 0.0):
    d.qpos[qadr] = q
    d.qpos[gj] = gap
    mujoco.mj_forward(m, d)
    c1 = centroid(pad["gripper_link1"])
    c2 = centroid(pad["gripper_link2"])
    v = c1 - c2
    v /= np.linalg.norm(v)
    R6 = d.xmat[l6].reshape(3, 3)
    tool = R6[:, 2]
    print(f"\n张开 {gap*1000:3.0f} mm:")
    print(f"  指1 垫片中心 {np.round(c1,4)}")
    print(f"  指2 垫片中心 {np.round(c2,4)}")
    print(f"  分开方向 {np.round(v,3)}   间距 {np.linalg.norm(c1-c2)*1000:.1f} mm")
    print(f"  工具轴(link6 +z) {np.round(tool,3)}")
    print(f"  分开方向·工具轴 = {v @ tool:+.3f}  (应接近 0)")
    print(f"  分开方向·世界x  = {v[0]:+.3f}  (若接近 ±1 则沿圆柱轴夹 -> 错)")
    print(f"  分开方向·世界y  = {v[1]:+.3f}  (应接近 ±1)")
