# -*- coding: utf-8 -*-
"""专家轨迹 v4: 6D 位姿 IK + 重力补偿 + 慢速抬升。

v3 的问题: 位置和姿态分开解, 结果工具轴斜 40°, 圆柱被挤出去。
v4: 位置 + 姿态同时优化, 夹爪严格垂直向下。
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

GRAV_COMP = os.environ.get("GRAV_COMP", "1") == "1"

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
GK = float(os.environ.get("GK", "0"))
if GK > 0:
    m.actuator_gainprm[gact][0] = GK
    m.actuator_biasprm[gact][1] = -GK
    print(f"[覆盖夹爪刚度 kp = {GK}]")
GF = float(os.environ.get("GF", "0"))
if GF > 0:
    m.actuator_forcerange[gact] = [-GF, GF]
    print(f"[覆盖夹爪力限 = {GF} N]")
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
DOWN = np.array([0.0, 0.0, -1.0])
CLOSE_Y = np.array([0.0, 1.0, 0.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_target(close_dir=CLOSE_Y):
    z = DOWN / np.linalg.norm(DOWN)
    x = close_dir - z * (z @ close_dir)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p_tgt, R_tgt, q0, iters=400, lam=0.02, w_rot=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, R = frame()
        ep = p_tgt - mid
        Re = R_tgt @ R.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang / (2 * np.sin(ang)) * np.array(
            [Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        Jp = jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr]
        J = np.vstack([Jp, w_rot * jr[:3, dadr]])
        err = np.concatenate([ep, w_rot * eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, R = frame()
    Re = R_tgt @ R.T
    ang = np.degrees(np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1)))
    return q, float(np.linalg.norm(p_tgt - mid)), float(ang)


RNG = np.random.default_rng(0)


def ik6_multi(p_tgt, R_t, q_hint):
    best = None
    starts = [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(8)]
    for q0 in starts:
        q, dp, da = ik6(p_tgt, R_t, q0)
        sc = dp + 0.001 * da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


def run(q_arm, q_grip, n=400):
    d.ctrl[acts] = q_arm
    d.ctrl[gact] = q_grip
    for _ in range(n):
        if GRAV_COMP:
            d.qfrc_applied[:] = 0.0
            d.qfrc_applied[dadr] = d.qfrc_bias[dadr]   # 只补偿机械臂 6 个关节
        mujoco.mj_step(m, d)


def contacts():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & f_geoms)
               and ({d.contact[i].geom1, d.contact[i].geom2} & o_geoms))


def spacing():
    return float(np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000)


print("=" * 70)
print(f"专家轨迹 v4   (重力补偿 {'开' if GRAV_COMP else '关'})")
print("=" * 70)
mujoco.mj_resetData(m, d)
# 把物块移到 x=0.45 (垂直抓取可达性 0.0mm/0.0°)
OBJ_X = float(os.environ.get("OBJ_X", "0.45"))
oq = m.jnt_qposadr[m.joint("target_free").id]
d.qpos[oq + 0] = OBJ_X
d.qpos[oq + 1] = 0.0
d.qpos[oq + 2] = 0.405
d.qpos[oq + 3:oq + 7] = [1.0, 0.0, 0.0, 0.0]
mujoco.mj_forward(m, d)
o0 = d.xpos[obj].copy()
R_t = R_target()
print(f"  物块: {np.round(o0,4)}   目标姿态: 工具轴 {np.round(R_t[:,2],2)}"
      f" 闭合轴 {np.round(R_t[:,1],2)}")

p_grasp = o0.copy()
p_pre = p_grasp + np.array([0, 0, 0.14])

run(np.zeros(6), 0.09, 400)
print(f"  1) 开爪: 间距 {spacing():.0f} mm")

q, dp, da = ik6_multi(p_pre, R_t, np.zeros(6))
run(q, 0.09, 500)
mid, R = frame()
print(f"  2) 预备位: 误差 {np.linalg.norm(p_pre-mid)*1000:.1f} mm  姿态 {da:.1f}°"
      f"  工具轴 {np.round(R[:,2],2)}")

q, dp, da = ik6_multi(p_grasp, R_t, q)
run(q, 0.09, 600)
mid, R = frame()
print(f"  3) 抓取位: 误差 {np.linalg.norm(p_grasp-mid)*1000:.1f} mm  姿态 {da:.1f}°"
      f"  间距 {spacing():.0f} mm  接触 {contacts()}  工具轴 {np.round(R[:,2],2)}")

for gcmd in (0.06, 0.03, 0.015, 0.0):
    run(q, gcmd, 350)
    print(f"  4) 闭合 {gcmd*1000:4.0f} mm cmd: 间距 {spacing():5.1f} mm"
          f"  接触 {contacts()}  物块 z {d.xpos[obj][2]*1000:.1f}")

print("  5) 慢速抬升:")
qq = q
for k in range(1, 8):
    p_step = p_grasp + np.array([0, 0, 0.015 * k])
    qq, dp, da = ik6_multi(p_step, R_t, qq)
    run(qq, 0.0, 300)
    mid, R = frame()
    print(f"       +{k*15:3d} mm: 抓取点 z={mid[2]*1000:6.1f}  物块 z={d.xpos[obj][2]*1000:6.1f}"
          f"  接触 {contacts()}  间距 {spacing():3.0f}  姿态 {da:4.1f}°")

dz = (d.xpos[obj][2] - o0[2]) * 1000
print()
print(f"  {'✅ 成功' if dz > 30 else ('⚠️ 微弱' if dz > 5 else '❌ 未抓起')}  抬升 {dz:+.1f} mm")
