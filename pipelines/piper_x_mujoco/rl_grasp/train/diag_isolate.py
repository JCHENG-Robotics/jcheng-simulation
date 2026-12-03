# -*- coding: utf-8 -*-
"""隔离实验: 把物块直接放到两指中间, 再闭合抬起。

能抬起来 -> 夹持机构没问题, 之前失败是对准问题
抬不起来 -> 接触/摩擦有问题
"""
import os
import sys

import mujoco
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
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


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def clip_dir(v):
    return v / (np.linalg.norm(v) + 1e-9)


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = clip_dir(np.array([1.0, 0, 0]) - z * z[0])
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


def run(qa, qg, n=350):
    d.ctrl[acts] = qa
    d.ctrl[gact] = qg
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def ncon_f():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & f_geoms)
               and ({d.contact[i].geom1, d.contact[i].geom2} & o_geoms))


print("=" * 68)
print("隔离实验: 物块直接放进两指中间")
print("=" * 68)

# 1) 摆一个张开姿态, 指尖朝下, 高度 0.45 (物块中心高)
target = np.array([0.45, 0.0, 0.45])
Rt = R_tgt()
q, dp, da = ik_multi(target, Rt, np.zeros(6))
print(f"  姿态 IK: 误差 {dp*1000:.1f} mm  姿态 {da:.1f}°")
mujoco.mj_resetData(m, d)
d.qpos[qadr] = q
d.qpos[oq:oq + 3] = [0.45, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
run(q, 0.09, 400)
mid, R = frame()
print(f"  张开: 指尖中点 {np.round(mid,4)}  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f} mm")

# 2) 把物块瞬移到两指中间
mid, R = frame()
cz = mid + np.array([0, 0, 0.012])       # 稍微往下, 让手指夹住中部
d.qpos[oq:oq + 3] = cz
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
d.qvel[6:] = 0.0
mujoco.mj_forward(m, d)
print(f"  物块瞬移到 {np.round(d.xpos[obj],4)}")

# 3) 闭合
for g in (0.05, 0.02, 0.0):
    run(q, g, 300)
    print(f"  闭合 {g*1000:3.0f}: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}"
          f"  接触 {ncon_f()}  物块 {np.round(d.xpos[obj],3)}  z={d.xpos[obj][2]*1000:.1f}")

z0 = d.xpos[obj][2]

# 4) 抬起
print("  抬起:")
qq = q
for k in range(1, 7):
    qq, dp, da = ik_multi(target + np.array([0, 0, 0.02 * k]), Rt, qq)
    run(qq, 0.0, 300)
    print(f"    +{k*20:3d} mm: 物块 z {d.xpos[obj][2]*1000:6.1f}  接触 {ncon_f()}"
          f"  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:3.0f}")

dz = (d.xpos[obj][2] - z0) * 1000
print(f"\n  {'✅ 夹住了' if dz > 30 else '❌ 夹不住'}  相对抬升 {dz:+.1f} mm")
