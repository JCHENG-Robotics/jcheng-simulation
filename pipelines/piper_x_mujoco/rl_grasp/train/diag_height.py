# -*- coding: utf-8 -*-
"""隔离实验 v2（修正坐标系）: 抓取高度扫描 + 桌面碰撞检测。

物块: Ø50 圆柱, 中心 z=0.405, 顶部 z=0.430, 桌面 z=0.380
手指垫片沿抓取方向长度约 56 mm -> 抓取点太低会让指尖戳到桌面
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
t_geoms = {g for g in range(m.ngeom)
           if "table" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY,
                                            m.geom_bodyid[g]) or "")}


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_down():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([1.0, 0, 0])
    x = x - z * (z @ x)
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


def ncon(setA, setB):
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & setA)
               and ({d.contact[i].geom1, d.contact[i].geom2} & setB))


def pad_z():
    out = []
    for g in f_geoms:
        mid = m.geom_dataid[g]
        adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
        R = d.geom_xmat[g].reshape(3, 3)
        w = v @ R.T + d.geom_xpos[g]
        out.append((w[:, 2].min(), w[:, 2].max()))
    return min(a for a, _ in out), max(b for _, b in out)


Rt = R_down()
X = float(os.environ.get("OBJ_X", "0.45"))

for gz in (0.378, 0.385, 0.392, 0.400):
    print("\n" + "=" * 64)
    print(f"抓取点高度 z = {gz*1000:.0f} mm  (物块中心 405, 顶部 430, 桌面 380)")
    print("=" * 64)
    mujoco.mj_resetData(m, d)
    d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
    d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)

    run(np.zeros(6), 0.09, 250)
    p_g = np.array([X, 0.0, gz])
    q, dp, da = ik_multi(p_g + np.array([0, 0, 0.12]), Rt, np.zeros(6))
    run(q, 0.09, 350)
    q, dp, da = ik_multi(p_g, Rt, q)
    run(q, 0.09, 450)
    zm, zM = pad_z()
    print(f"  到位: 误差 {dp*1000:.1f} mm  姿态 {da:.1f}°  垫片 z [{zm*1000:.0f}, {zM*1000:.0f}]"
          f"  指-桌接触 {ncon(f_geoms, t_geoms)}")

    for g in (0.05, 0.02, 0.0):
        run(q, g, 250)
        print(f"  闭合 {g*1000:3.0f}: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}"
              f"  指-物 {ncon(f_geoms, o_geoms)}  指-桌 {ncon(f_geoms, t_geoms)}"
              f"  物块 z {d.xpos[obj][2]*1000:.1f}")

    z0 = d.xpos[obj][2]
    qq = q
    for k in (1, 3, 5):
        qq, dp, da = ik_multi(p_g + np.array([0, 0, 0.02 * k]), Rt, qq)
        run(qq, 0.0, 300)
    dz = (d.xpos[obj][2] - z0) * 1000
    print(f"  抬 100mm: 物块 z {d.xpos[obj][2]*1000:.1f}  接触 {ncon(f_geoms, o_geoms)}"
          f"  抬升 {dz:+.1f} mm  {'✅ 抓住' if dz > 30 else '❌ 没抓住'}")
