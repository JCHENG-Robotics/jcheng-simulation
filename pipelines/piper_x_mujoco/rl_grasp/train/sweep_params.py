# -*- coding: utf-8 -*-
"""参数矩阵: 摩擦 x 夹持力, 找能抓住的组合。"""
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

MUV = float(os.environ.get("MUV", "0.8"))
GKP = float(os.environ.get("GK", "200"))
GZ = float(os.environ.get("GZ", "0.380"))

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

# 参数覆盖
if GKP != 200:
    m.actuator_gainprm[gact][0] = GKP
    m.actuator_biasprm[gact][1] = -GKP
for g in f_geoms | o_geoms:
    m.geom_friction[g][0] = MUV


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


def run(qa, qg, n=250):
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


Rt = R_tgt()
X = 0.45
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(80):
    mujoco.mj_step(m, d)
o0 = d.xpos[obj].copy()

run(np.zeros(6), 0.09, 200)
p_g = np.array([X, 0.0, GZ])
q, _ = ik_multi(p_g + np.array([0, 0, 0.13]), Rt, np.zeros(6))
run(q, 0.09, 250)
q, _ = ik_multi(p_g, Rt, q)
run(q, 0.09, 300)

# 慢慢闭合
for gcmd in (0.06, 0.04, 0.02, 0.0):
    run(q, gcmd, 200)
sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
print(f"  闭合: 间距 {sp:.1f}mm  接触 {nc(f_geoms, o_geoms)}")

# 慢慢抬
z0 = d.xpos[obj][2]
qq = q
for k in (1, 2, 3, 4):
    qq, _ = ik_multi(p_g + np.array([0, 0, 0.02 * k]), Rt, qq)
    run(qq, 0.0, 250)
    print(f"    抬 {k*20:3d}mm: 物块 z {d.xpos[obj][2]*1000:6.1f}  间距 "
          f"{np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}  接触 {nc(f_geoms, o_geoms)}")
dz = (d.xpos[obj][2] - z0) * 1000
print(f"  结果: 摩擦 {MUV} 夹爪kp {GKP:.0f} 目标z {GZ*1000:.0f} -> 抬升 {dz:+.1f} mm "
      f"{'✅ 抓住' if dz > 25 else '❌'}")
