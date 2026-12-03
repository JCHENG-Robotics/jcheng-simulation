# -*- coding: utf-8 -*-
"""判断下滑来源: 物块相对手指滑动, 还是手臂整体下沉。"""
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
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}

GK = float(os.environ.get("GK", "600"))
m.actuator_gainprm[gact][0] = GK
m.actuator_biasprm[gact][1] = -GK

# 接触维度与扭转/滚动摩擦
CD = int(os.environ.get("CONDIM", "3"))
SPIN = float(os.environ.get("SPIN", "0.0"))
ROLL = float(os.environ.get("ROLL", "0.0"))
if CD != 3:
    for g in list(f_geoms) + list(o_geoms):
        m.geom_condim[g] = CD
    for g in o_geoms:
        m.geom_friction[g][1] = SPIN
        m.geom_friction[g][2] = ROLL
    print(f"[condim={CD} spin={SPIN} roll={ROLL}]")


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0])
    x -= z * (z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p_tgt, R_t, q0, iters=350, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, R = frame()
        ep = p_tgt - mid
        Re = R_t @ R.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang / (2 * np.sin(ang)) * np.array(
            [Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        Jp = jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr]
        J = np.vstack([Jp, w * jr[:3, dadr]])
        err = np.concatenate([ep, w * eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


RNG = np.random.default_rng(0)


def ik_multi(p, R_t, q_hint):
    best = None
    for q0 in [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(6)]:
        q = ik6(p, R_t, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, _ = frame()
        dp = float(np.linalg.norm(p - mid))
        if best is None or dp < best[0]:
            best = (dp, q)
    return best[1], best[0]


def stepn(n):
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def interp(qa, qb, n, g0, g1):
    for i in range(n):
        s = i / max(n - 1, 1)
        s = 0.5 - 0.5 * np.cos(np.pi * s)
        d.ctrl[acts] = (1 - s) * qa + s * qb
        d.ctrl[gact] = (1 - s) * g0 + s * g1
        stepn(40)


Rt = R_tgt()
X = 0.45
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
stepn(60)
o0 = d.xpos[obj].copy()

d.ctrl[acts] = np.zeros(6)
d.ctrl[gact] = 0.09
stepn(80)

p_g = np.array([X, 0.0, o0[2] - 0.020])
q_pre, _ = ik_multi(p_g + np.array([0, 0, 0.14]), Rt, np.zeros(6))
q_g, _ = ik_multi(p_g, Rt, q_pre)
q_l, _ = ik_multi(p_g + np.array([0, 0, 0.14]), Rt, q_g)

interp(np.zeros(6), q_pre, 25, 0.09, 0.09)
interp(q_pre, q_g, 30, 0.09, 0.09)
interp(q_g, q_g, 30, 0.09, 0.0)
interp(q_g, q_l, 40, 0.0, 0.0)

print(f"  抬到位后开始计时 (kp={GK:.0f})")
print(f"  {'t(s)':>6}{'夹爪z':>10}{'物块z':>10}{'物块相对夹爪':>14}{'间距':>8}")
e0 = 0.5 * (d.xpos[b1] + d.xpos[b2])
z0 = d.xpos[obj][2]
for k in range(13):
    ee = 0.5 * (d.xpos[b1] + d.xpos[b2])
    oz = d.xpos[obj][2]
    sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
    if k in (0, 12):
        print(f"  {k*0.2:6.1f}{ee[2]*1000:10.1f}{oz*1000:10.1f}"
              f"{(oz - ee[2])*1000:14.1f}{sp:8.1f}")
    stepn(200)          # 0.2 秒
