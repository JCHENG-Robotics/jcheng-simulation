# -*- coding: utf-8 -*-
"""对照实验: 同样的抓取流程, 物块换成 30mm 立方体 (以前能抓成功)。

如果在立方体上能抓住 -> 问题在圆柱(尺寸/朝向/滚动)
如果立方体也抓不住 -> 抓取流程本身有问题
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

SHAPE = os.environ.get("SHAPE", "box")     # box | cyl

spec = mujoco.MjSpec.from_file(C.SCENE)
for g in spec.geoms:
    p = getattr(g, "parent", None)
    if p is not None and p.name == "target":
        if SHAPE == "box":
            g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.meshname = ""
            g.size = np.array([0.015, 0.015, 0.015])
            g.quat = np.array([1.0, 0, 0, 0])
        print(f"物块设为 {SHAPE}: type={g.type} size={g.size}")
m = spec.compile()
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


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_down():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([1.0, 0, 0])
    x -= z * (z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p_tgt, R_t, q0, iters=400, lam=0.02, w=0.5):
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
    mid, R = frame()
    ang = np.degrees(np.arccos(np.clip((np.trace(R_t @ R.T) - 1) / 2, -1, 1)))
    return q, float(np.linalg.norm(p_tgt - mid)), float(ang)


RNG = np.random.default_rng(0)


def ik_multi(p, R_t, q_hint):
    best = None
    for q0 in [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(8)]:
        q, dp, da = ik6(p, R_t, q0)
        sc = dp + 0.001 * da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


def run(qa, qg, n=300):
    d.ctrl[acts] = qa
    d.ctrl[gact] = qg
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def nc(A, B):
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & A)
               and ({d.contact[i].geom1, d.contact[i].geom2} & B))


Rt = R_down()
X = 0.45
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
mujoco.mj_step(m, d)
mujoco.mj_step(m, d)
for _ in range(500):        # 让物块落稳
    mujoco.mj_step(m, d)
oz = d.xpos[obj].copy()
print(f"\n物块静止在 {np.round(oz,4)}")

run(np.zeros(6), 0.09, 250)
print(f"张开: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f} mm")

# 抓取点: 物块中心稍下方(指尖对准物块)
for dz in (0.0, -0.01, -0.02, 0.01):
    p_g = np.array([X, 0.0, oz[2] + dz])
    q, dp, da = ik_multi(p_g + np.array([0, 0, 0.12]), Rt, np.zeros(6))
    run(q, 0.09, 300)
    q, dp, da = ik_multi(p_g, Rt, q)
    run(q, 0.09, 400)
    for g in (0.05, 0.0):
        run(q, g, 250)
    sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
    c = nc(f_geoms, o_geoms)
    z0 = d.xpos[obj][2]
    ee_before = 0.5 * (d.xpos[b1] + d.xpos[b2])
    qq, _, _ = ik_multi(p_g + np.array([0, 0, 0.10]), Rt, q)
    run(qq, 0.0, 400)
    ee_after = 0.5 * (d.xpos[b1] + d.xpos[b2])
    dz_lift = (d.xpos[obj][2] - z0) * 1000
    print(f"      手臂抬升 {((ee_after-ee_before)[2])*1000:+6.1f} mm"
          f"  夹爪间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}"
          f"  接触 {nc(f_geoms, o_geoms)}")
    print(f"  dz={dz*1000:+4.0f}mm: IK误差 {dp*1000:4.1f}mm  闭合间距 {sp:5.1f}"
          f"  接触 {c}  抬升 {dz_lift:+6.1f} mm  {'✅' if dz_lift > 20 else '❌'}")
