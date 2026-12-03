# -*- coding: utf-8 -*-
"""用"垫片质心"当 TCP 做抓取（而不是两指 body 中点）。

流程: 平滑下降到 垫片质心=物块中心 -> 闭合 -> 抬起
不瞬移进物体, 全程从上方接近。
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
acts = [m.actuator(f"act_{j}").id for j in JN]
gact = m.actuator("act_gripper").id
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
oq = m.jnt_qposadr[m.joint("target_free").id]
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
pads = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
        and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
fg = set(pads)
og = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}


def tcp():
    """垫片质心 (世界)"""
    return np.mean([d.geom_xpos[g] for g in pads], axis=0)


def R_frame():
    return d.xmat[l6].reshape(3, 3).copy()


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def ik_tcp(p, R, q0, iters=500, lam=0.03, w=0.4):
    q = q0.copy()
    mujoco.mj_forward(m, d)
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        c = tcp()
        Rn = R_frame()
        ep = p - c
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2,1]-Re[1,2], Re[0,2]-Re[2,0], Re[1,0]-Re[0,1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr] - skew(c - d.xpos[l6]) @ jr[:3, dadr],
                       w * jr[:3, dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2*np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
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
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(6)]:
        q = ik_tcp(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        dp = np.linalg.norm(p - tcp())
        Rn = R_frame()
        da = np.degrees(np.arccos(np.clip((np.trace(R @ Rn.T)-1)/2, -1, 1)))
        sc = dp + 0.0005*da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


def stepn(n):
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def interp(qa, qb, n, g0, g1):
    for i in range(n):
        s = 0.5 - 0.5*np.cos(np.pi*i/max(n-1, 1))
        d.ctrl[acts] = (1-s)*qa + s*qb
        d.ctrl[gact] = (1-s)*g0 + s*g1
        stepn(40)


def nc():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
               and ({d.contact[i].geom1, d.contact[i].geom2} & og))


Rt = R_tgt()
X = 0.45
mujoco.mj_resetData(m, d)
d.qpos[oq:oq+3] = [X, 0.0, 0.405]
d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
stepn(80)
o0 = d.xpos[obj].copy()
print(f"物块 {np.round(o0,4)}")

d.ctrl[acts] = np.zeros(6)
d.ctrl[gact] = 0.1
stepn(80)
print(f"张开: 垫片质心 {np.round(tcp(),4)}")

for dz in (0.02, 0.0, -0.02):
    p_g = o0 + np.array([0, 0, dz])
    q_pre, e1, a1 = ik_multi(p_g + np.array([0, 0, 0.10]), Rt, np.zeros(6))
    q_g, e2, a2 = ik_multi(p_g, Rt, q_pre)
    q_l, e3, a3 = ik_multi(p_g + np.array([0, 0, 0.12]), Rt, q_g)
    print(f"\n目标(垫片质心) z={p_g[2]*1000:.0f}: IK {e2*1000:.1f} mm / {a2:.0f}°")
    print(f"  预备 {e1*1000:.1f}mm 抬起 {e3*1000:.1f}mm")

    interp(np.zeros(6), q_pre, 25, 0.1, 0.1)
    stepn(300)
    interp(q_pre, q_g, 30, 0.1, 0.1)
    stepn(400)          # 停稳再测
    c_now = tcp()
    print(f"  到位: 垫片质心 {np.round(c_now,4)}  接触 {nc()}"
          f"  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f}")
    interp(q_g, q_g, 30, 0.1, 0.0)
    stepn(400)
    print(f"  闭合: 接触 {nc()}  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f}")
    interp(q_g, q_l, 40, 0.0, 0.0)
    lift = (d.xpos[obj][2] - o0[2])*1000
    stepn(500)
    hold = (d.xpos[obj][2] - o0[2])*1000
    print(f"  抬起 {lift:+.1f} mm   保持后 {hold:+.1f} mm"
          f"   {'✅ 成功' if hold > 60 else ('⚠️' if hold > 10 else '❌')}")
