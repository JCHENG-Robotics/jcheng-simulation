# -*- coding: utf-8 -*-
"""检查当前模型状态 + 跑一次专家抓取，看改动效果。"""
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

print("=" * 66)
print("当前模型状态")
print("=" * 66)
print(f"  neq={m.neq}  nexclude={m.nexclude}  nsensor={m.nsensor}  nsensor={m.nsensor}")
print(f"  nsite={m.nsite}  ngeom={m.ngeom}  njnt={m.njnt}")

print("\n  垫片 geom:")
pad = []
for g in range(m.ngeom):
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
    if bn in ("gripper_link1", "gripper_link2"):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"
        t = "BOX" if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX else \
            ("MESH" if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH else str(m.geom_type[g]))
        print(f"    {bn}: {nm}  type={t}  size={np.round(m.geom_size[g],4)}"
              f"  condim={m.geom_condim[g]}  contype={m.geom_contype[g]}")
        pad.append(g)

print("\n  equality:")
for e in range(m.neq):
    n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.eq_obj1id[e])
    n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.eq_obj2id[e])
    print(f"    {n1} = {m.eq_data[e][1]:+.2f} * {n2}   solref={np.round(m.eq_solref[e],3)}")

print("\n  exclude:")
for e in range(m.nexclude):
    sig = m.exclude_signature[e]
    b1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, (sig >> 16) & 0xFFFF)
    b2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, sig & 0xFFFF)
    print(f"    {b1} <-> {b2}")

print("\n  site:")
for s in range(m.nsite):
    print(f"    {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, s)}")

# ---- 专家抓取测试 ----
print()
print("=" * 66)
print("专家抓取测试")
print("=" * 66)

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
fg = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
og = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}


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


def ik6(p, R, q0, iters=350, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        ep = p - mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang / (2 * np.sin(ang)) * np.array(
            [Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr],
                       w * jr[:3, dadr]])
        err = np.concatenate([ep, w * eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, Rn = frame()
    ang = np.degrees(np.arccos(np.clip((np.trace(R @ Rn.T) - 1) / 2, -1, 1)))
    return q, float(np.linalg.norm(p - mid)), float(ang)


RNG = np.random.default_rng(0)


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(6)]:
        q, dp, da = ik6(p, R, q0)
        if best is None or dp + 0.001 * da < best[0]:
            best = (dp + 0.001 * da, q, dp, da)
    return best[1], best[2], best[3]


def stepn(n):
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def interp(qa, qb, n, g0, g1):
    for i in range(n):
        s = 0.5 - 0.5 * np.cos(np.pi * i / max(n - 1, 1))
        d.ctrl[acts] = (1 - s) * qa + s * qb
        d.ctrl[gact] = (1 - s) * g0 + s * g1
        stepn(40)


def nc():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
               and ({d.contact[i].geom1, d.contact[i].geom2} & og))


Rt = R_tgt()
X = 0.45
mujoco.mj_resetData(m, d)
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
stepn(60)
o0 = d.xpos[obj].copy()
print(f"  物块 {np.round(o0,3)}")

d.ctrl[acts] = np.zeros(6)
d.ctrl[gact] = 0.1
stepn(80)

p_g = np.array([X, 0.0, o0[2] - 0.02])
q_pre, e1, a1 = ik_multi(p_g + np.array([0, 0, 0.14]), Rt, np.zeros(6))
q_g, e2, a2 = ik_multi(p_g, Rt, q_pre)
q_l, e3, a3 = ik_multi(p_g + np.array([0, 0, 0.14]), Rt, q_g)
print(f"  IK: {e1*1000:.1f}/{e2*1000:.1f}/{e3*1000:.1f} mm, 姿态 {a1:.0f}/{a2:.0f}/{a3:.0f}°")

interp(np.zeros(6), q_pre, 25, 0.1, 0.1)
interp(q_pre, q_g, 30, 0.1, 0.1)
print(f"  到位: 接触 {nc()}  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f}")
interp(q_g, q_g, 30, 0.1, 0.0)
print(f"  闭合: 接触 {nc()}  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f}")
interp(q_g, q_l, 40, 0.0, 0.0)
lift = (d.xpos[obj][2] - o0[2]) * 1000
stepn(600)
hold = (d.xpos[obj][2] - o0[2]) * 1000
print(f"  抬起: {lift:+.1f} mm   保持 2.4s: {hold:+.1f} mm   下滑 {lift-hold:.1f} mm")
print(f"\n  {'✅ 抓取成功' if hold > 60 else ('⚠️ 部分' if hold > 10 else '❌ 失败')}")
