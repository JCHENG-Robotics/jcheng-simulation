# -*- coding: utf-8 -*-
"""专家轨迹测试: IK 规划 -> 张开 -> 下降 -> 闭合 -> 抬起。

若此脚本能抓起物块, 说明场景/物理/几何都正确, PPO 的问题只在探索与奖励。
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
gadr = m.jnt_qposadr[m.joint("gripper").id]
l6, f1, f2 = m.body("link6").id, m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (f1, f2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
DOWN = np.array([0.0, 0.0, -1.0])
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def fk(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return 0.5 * (d.xpos[f1] + d.xpos[f2]), d.xmat[l6].reshape(3, 3).copy()


def ik_once(target, q0, iters=400, lam=0.05):
    q = q0.copy()
    for _ in range(iters):
        ee, R = fk(q)
        err = np.concatenate([target - ee, 0.5 * np.cross(R[:, 2], DOWN)])
        if np.linalg.norm(err) < 1e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        Jp = jp[:3, dadr] - skew(ee - d.xpos[l6]) @ jr[:3, dadr]
        J = np.vstack([Jp, 0.5 * jr[:3, dadr]])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.3, 0.3), lo, hi)
    ee, R = fk(q)
    return q, float(np.linalg.norm(target - ee)), float(
        np.degrees(np.arccos(np.clip(R[:, 2] @ DOWN, -1, 1))))


def ik(target, q0=None, n=10, seed=0):
    rng = np.random.default_rng(seed)
    starts = [np.zeros(6) if q0 is None else q0]
    starts += [rng.uniform(lo * 0.5, hi * 0.5) for _ in range(n)]
    best = None
    for s in starts:
        q, dp, ang = ik_once(target, s)
        sc = dp + 0.002 * ang
        if best is None or sc < best[0]:
            best = (sc, q, dp, ang)
    return best[1], best[2], best[3]


def n_finger_contacts():
    c = 0
    for i in range(d.ncon):
        g1, g2 = d.contact[i].geom1, d.contact[i].geom2
        if (g1 in f_geoms and g2 in o_geoms) or (g2 in f_geoms and g1 in o_geoms):
            c += 1
    return c


def run(ctrl_arm, ctrl_grip, n_steps):
    d.ctrl[acts] = ctrl_arm
    d.ctrl[gact] = ctrl_grip
    for _ in range(n_steps):
        mujoco.mj_step(m, d)


print("=" * 66)
print("专家轨迹测试")
print("=" * 66)

mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
obj_pos0 = d.xpos[obj].copy()
print(f"  物块初始: {np.round(obj_pos0, 3)}")

grasp_z = obj_pos0[2] + 0.005          # 指尖略高于物块中心
pre = np.array([obj_pos0[0], obj_pos0[1], grasp_z + 0.12])
tgt = np.array([obj_pos0[0], obj_pos0[1], grasp_z])

q_pre, dp1, a1 = ik(pre)
q_grasp, dp2, a2 = ik(tgt, q0=q_pre, n=4)
print(f"  预备位姿: 偏差 {dp1*1000:.1f} mm, 朝向 {a1:.1f}°")
print(f"  抓取位姿: 偏差 {dp2*1000:.1f} mm, 朝向 {a2:.1f}°")
if dp2 > 0.02 or a2 > 20:
    print("  !! 抓取位姿求解失败")

def goto(target, q_init, grip, iters=4, steps=400):
    """闭环: IK -> 执行 -> 测实际指尖 -> 用误差修正目标, 重复若干次"""
    q = q_init
    for k in range(iters):
        q, dp, ang = ik(target, q0=q)
        run(q, grip, steps)
        ee = 0.5 * (d.xpos[f1] + d.xpos[f2])
        err = target - ee
        if np.linalg.norm(err) < 0.008:
            break
        target = target + err * 0.9      # 用实际误差补偿
    return q


# 1) 移到预备位姿(张开, 闭环修正)
q_pre = goto(pre, q_pre, 0.09)
print(f"  到预备位: 指尖 {np.round(0.5*(d.xpos[f1]+d.xpos[f2]), 3)}  开度 {d.qpos[gadr]*1000:.0f} mm")

# 2) 下降到抓取位姿(闭环)
q_grasp = goto(tgt, q_grasp, 0.09)
print(f"  到抓取位: 指尖 {np.round(0.5*(d.xpos[f1]+d.xpos[f2]), 3)}  开度 {d.qpos[gadr]*1000:.0f} mm"
      f"  手指接触 {n_finger_contacts()}")

# 3) 闭合
run(q_grasp, 0.0, 600)
print(f"  闭合后:   开度 {d.qpos[gadr]*1000:.0f} mm  手指接触 {n_finger_contacts()}"
      f"  物块高度 {d.xpos[obj][2]*1000:.1f} mm")

# 4) 抬起
q_lift = q_grasp.copy()
q_lift[1] += np.radians(20)             # j2 抬起
run(q_lift, 0.0, 800)
h = d.xpos[obj][2]
print(f"  抬起后:   物块高度 {h*1000:.1f} mm  手指接触 {n_finger_contacts()}")

lift_mm = (h - obj_pos0[2]) * 1000
print()
if lift_mm > 30:
    print(f"  ✅ 专家成功, 抬升 {lift_mm:.1f} mm")
elif lift_mm > 8:
    print(f"  ⚠️ 抬升 {lift_mm:.1f} mm (抓不稳)")
else:
    print(f"  ❌ 抬不起 ({lift_mm:.1f} mm)")
