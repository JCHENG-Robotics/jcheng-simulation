# -*- coding: utf-8 -*-
"""可行性诊断：这个任务物理上能不能做到？

步骤:
    1. 随机搜索 + 局部细化, 找一个"夹爪朝下、指尖对准物块"的关节构型
    2. 张开夹爪 -> 降到物块 -> 闭合 -> 抬起
    3. 报告物块是否被抬起

如果这一步失败, 说明是场景/物理问题, PPO 再练也学不会。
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
gadr = m.jnt_qposadr[m.joint("gripper").id]
gact = m.actuator("act_gripper").id
acts = [m.actuator(f"act_{j}").id for j in JN]

f1 = m.body("gripper_link1").id
f2 = m.body("gripper_link2").id
l6 = m.body("link6").id
obj = m.body("target").id


def ee_pos():
    return 0.5 * (d.xpos[f1] + d.xpos[f2])


def tool_dir():
    """夹爪前向 = link6 的 -z"""
    return -d.xmat[l6].reshape(3, 3)[:, 2]


def set_q(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)


def score(q, target, down=np.array([0, 0, -1.0])):
    set_q(q)
    dp = np.linalg.norm(ee_pos() - target)
    ang = np.degrees(np.arccos(np.clip(tool_dir() @ down, -1, 1)))
    return dp + 0.01 * ang, dp, ang


def find_pose(target, n=40000, seed=0):
    rng = np.random.default_rng(seed)
    best, bestq = 1e9, None
    for _ in range(n):
        q = rng.uniform(lo, hi)
        s, dp, ang = score(q, target)
        if s < best:
            best, bestq = s, q.copy()
    # 局部细化
    sigma = 0.25
    for it in range(60):
        improved = False
        for _ in range(300):
            q = np.clip(bestq + rng.normal(0, sigma, 6), lo, hi)
            s, dp, ang = score(q, target)
            if s < best:
                best, bestq, improved = s, q.copy(), True
        if not improved:
            sigma *= 0.6
    return bestq, best


target = np.array([0.65, 0.0, 0.405 + 0.065])
print("=" * 62)
print("可行性诊断")
print("=" * 62)
print(f"  物块位置: {np.round(d.xpos[obj], 3) if False else np.round([0.65,0,0.405],3)}")
print(f"  目标指尖: {np.round(target, 3)}  (物块上方 65 mm, 夹爪朝下)")

q_grasp, s = find_pose(target)
s, dp, ang = score(q_grasp, target)
print(f"  最佳构型: q = {np.round(q_grasp, 3)}")
print(f"             指尖偏差 {dp*1000:.1f} mm, 朝向偏差 {ang:.1f}°, 限位内 ✓")

# ---- 执行抓取 ----
mujoco.mj_resetData(m, d)
d.qpos[qadr] = q_grasp
d.qpos[gadr] = 0.09                     # 张开
mujoco.mj_forward(m, d)
d.ctrl[acts] = q_grasp
d.ctrl[gact] = 0.09
for _ in range(400):
    mujoco.mj_step(m, d)
h0 = d.xpos[obj][2]
print(f"\n  抓取前物块高度: {h0*1000:.1f} mm")

d.ctrl[gact] = 0.0                       # 闭合
for _ in range(400):
    mujoco.mj_step(m, d)
h_close = d.xpos[obj][2]
gap = d.qpos[gadr]
print(f"  闭合后物块高度: {h_close*1000:.1f} mm   夹爪开度 {gap*1000:.1f} mm")

# 抬起: 让 joint2 抬 15 度, joint3 收 10 度
q_lift = q_grasp.copy()
q_lift[1] += np.radians(15)
q_lift[2] -= np.radians(8)
d.ctrl[acts] = q_lift
for _ in range(600):
    mujoco.mj_step(m, d)
h_lift = d.xpos[obj][2]
print(f"  抬起后物块高度: {h_lift*1000:.1f} mm")

lift_mm = (h_lift - h0) * 1000
print()
if lift_mm > 20:
    print(f"  ✅ 抓起成功, 抬升 {lift_mm:.1f} mm —— 任务物理可行, PPO 学不会属于训练问题")
elif lift_mm > 5:
    print(f"  ⚠️ 只抬起 {lift_mm:.1f} mm —— 抓不稳(摩擦/夹持力不足)")
else:
    print(f"  ❌ 完全抬不起 ({lift_mm:.1f} mm) —— 物理或几何有问题")

# ---- 检查手指接触 ----
n_finger = 0
obj_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
finger_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (f1, f2)}
for i in range(d.ncon):
    c = d.contact[i]
    if (c.geom1 in finger_geoms and c.geom2 in obj_geoms) or \
       (c.geom2 in finger_geoms and c.geom1 in obj_geoms):
        n_finger += 1
print(f"  手指-物块接触点: {n_finger} 个")
print(f"  最终物块离地: {(h_lift - 0.38)*1000:.1f} mm")
