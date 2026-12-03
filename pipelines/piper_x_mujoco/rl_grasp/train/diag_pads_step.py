# -*- coding: utf-8 -*-
"""正确版: IK 到位 -> mj_step 真实开合 -> 测垫片与圆柱的真实世界包围盒 -> 逐步闭合看接触。"""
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
acts = [m.actuator(f"act_{j}").id for j in JN]
gact = m.actuator("act_gripper").id
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
oq = m.jnt_qposadr[m.joint("target_free").id]
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
pad = {bn: [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body(bn).id
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
       for bn in ("gripper_link1", "gripper_link2")}
fg = {g for gs in pad.values() for g in gs}
og = [g for g in range(m.ngeom) if m.geom_bodyid[g] == obj]


def pad_aabb(gs):
    pts = []
    for g in gs:
        c = d.geom_xpos[g]
        R = d.geom_xmat[g].reshape(3, 3)
        h = m.geom_size[g]
        for s in itertools.product((-1, 1), repeat=3):
            pts.append(c + R @ (np.array(s) * h))
    p = np.array(pts)
    return p.min(0), p.max(0)


def cyl_aabb():
    """圆柱真实包围盒: 轴沿 body x, 半径 r, 半长 L"""
    c = d.xpos[obj]
    R = d.xmat[obj].reshape(3, 3)
    r, L = m.geom_size[og[0]][0], m.geom_size[og[0]][1]
    pts = []
    for a in (-L, L):
        for th in np.linspace(0, 2*np.pi, 24, endpoint=False):
            pts.append(c + R @ np.array([a, r*np.cos(th), r*np.sin(th)]))
    p = np.array(pts)
    return p.min(0), p.max(0)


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
        ep = p-mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re)-1)/2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2, 1]-Re[1, 2], Re[0, 2]-Re[2, 0], Re[1, 0]-Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr]-skew(mid-d.xpos[l6]) @ jr[:3, dadr], w*jr[:3, dadr]])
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
Rt = R_tgt()
p_t = np.array([0.45, 0.0, 0.405])
best = None
for q0 in [np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(6)]:
    q = ik6(p_t, Rt, q0)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, Rn = frame()
    dp = np.linalg.norm(p_t-mid)
    da = np.degrees(np.arccos(np.clip((np.trace(Rt @ Rn.T)-1)/2, -1, 1)))
    if best is None or dp+0.001*da < best[0]:
        best = (dp+0.001*da, q, dp, da)
q, dp, da = best[1], best[2], best[3]
print(f"IK: 位置 {dp*1000:.1f} mm  姿态 {da:.1f}°")

# 放物块
mujoco.mj_resetData(m, d)
d.qpos[oq:oq+3] = [0.45, 0.0, 0.405]
d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(200):
    mujoco.mj_step(m, d)
d.qpos[qadr] = q

print("\n" + "=" * 70)
print("张开 → 闭合，每步 mj_step")
print("=" * 70)
d.ctrl[acts] = q
for cmd in (0.10, 0.075, 0.05, 0.04, 0.03, 0.02, 0.0):
    d.ctrl[gact] = cmd
    for _ in range(300):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)
    lo1, hi1 = pad_aabb(pad["gripper_link1"])
    lo2, hi2 = pad_aabb(pad["gripper_link2"])
    ob = cyl_aabb()
    nc = sum(1 for i in range(d.ncon)
             if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
             and ({d.contact[i].geom1, d.contact[i].geom2} & set(og)))
    print(f"\ncmd {cmd*1000:3.0f} mm  指间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}"
          f"  接触 {nc}")
    print(f"  指1 垫片 y[{lo1[1]:+.3f},{hi1[1]:+.3f}] z[{lo1[2]:.3f},{hi1[2]:.3f}]")
    print(f"  指2 垫片 y[{lo2[1]:+.3f},{hi2[1]:+.3f}] z[{lo2[2]:.3f},{hi2[2]:.3f}]")
    print(f"  圆柱    y[{ob[0][1]:+.3f},{ob[1][1]:+.3f}] z[{ob[0][2]:.3f},{ob[1][2]:.3f}]")
    print(f"  垫片内间隙 y: {min(hi1[1], hi2[1]) - max(lo1[1], lo2[1]):+.3f}"
          if False else
          f"  两片内侧 y: 指1 内={hi1[1]:+.3f}  指2 内={lo2[1]:+.3f}"
          f"  (间隙 {lo2[1]-hi1[1]:+.3f})")
