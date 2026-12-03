# -*- coding: utf-8 -*-
"""专家轨迹 v3: 线性流程, 每步打印实际位置, 便于定位问题。

流程: 开爪 -> 移到物块上方 -> 下降 -> 闭合 -> 抬起
姿态: 工具轴 link6+z 朝下, 闭合轴沿世界 y (与圆柱轴 x 垂直)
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
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}


def frame():
    mid = 0.5 * (d.xpos[b1] + d.xpos[b2])
    return mid, d.xmat[l6].reshape(3, 3).copy()


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def ik_position(p_tgt, q0, iters=200, lam=0.01):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, _ = frame()
        ep = p_tgt - mid
        if np.linalg.norm(ep) < 5e-4:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr]
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(3), ep)
        q = np.clip(q + np.clip(dq, -0.2, 0.2), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, _ = frame()
    return q, float(np.linalg.norm(p_tgt - mid))


def align_tool(q0, down=(0, 0, -1.0), iters=200):
    """让 link6 的 +z 指向 down, 保持位置基本不变"""
    down = np.array(down, float)
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, R = frame()
        tool = R[:, 2]
        eo = np.cross(tool, down)
        if np.linalg.norm(eo) < 1e-4:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = jr[:3, dadr]
        dq = J.T @ np.linalg.solve(J @ J.T + 0.02 ** 2 * np.eye(3), eo)
        q = np.clip(q + np.clip(dq, -0.2, 0.2), lo, hi)
    return q


GRAV_COMP = os.environ.get("GRAV_COMP", "1") == "1"


def run(q_arm, q_grip, n=400):
    d.ctrl[acts] = q_arm
    d.ctrl[gact] = q_grip
    for _ in range(n):
        if GRAV_COMP:
            d.qfrc_applied[:] = d.qfrc_bias      # 重力补偿前馈
        mujoco.mj_step(m, d)
    mid, R = frame()
    return mid, R


def contacts():
    c = 0
    for i in range(d.ncon):
        s = {d.contact[i].geom1, d.contact[i].geom2}
        if (s & f_geoms) and (s & o_geoms):
            c += 1
    return c


print("=" * 70)
print("专家轨迹 v3")
print("=" * 70)
mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
o0 = d.xpos[obj].copy()
print(f"  物块: {np.round(o0,4)}")

p_grasp = o0 + np.array([0, 0, 0.0])       # 抓取点 = 物块中心
p_pre = p_grasp + np.array([0, 0, 0.13])

# 1) 开爪
run(np.zeros(6), 0.09, 400)
print(f"  1) 开爪: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f} mm")

# 2) 解 IK: 先位置(预备位) 再对齐工具轴
q, err = ik_position(p_pre, np.zeros(6))
q = align_tool(q)
q, err = ik_position(p_pre, q)
mid, R = run(q, 0.09, 400)
print(f"  2) 预备位: 目标 {np.round(p_pre,3)} 实际 {np.round(mid,3)} 误差 {np.linalg.norm(p_pre-mid)*1000:.1f} mm")
print(f"            工具轴 {np.round(R[:,2],2)}")

# 3) 下降
q, err = ik_position(p_grasp, q)
q = align_tool(q)
q, err = ik_position(p_grasp, q)
mid, R = run(q, 0.09, 500)
print(f"  3) 抓取位: 目标 {np.round(p_grasp,3)} 实际 {np.round(mid,3)} 误差 {np.linalg.norm(p_grasp-mid)*1000:.1f} mm")
print(f"            间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f} mm  接触 {contacts()}"
      f"  工具轴 {np.round(R[:,2],2)}")

# 4) 闭合
mid, R = run(q, 0.0, 600)
print(f"  4) 闭合: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f} mm  接触 {contacts()}"
      f"  物块高度 {d.xpos[obj][2]*1000:.1f}")

# 5) 慢速分段抬升
qq = q
for k in range(1, 8):
    p_step = p_grasp + np.array([0, 0, 0.015 * k])
    qq, e = ik_position(p_step, qq)
    qq = align_tool(qq)
    qq, e = ik_position(p_step, qq)
    d.ctrl[acts] = qq
    d.ctrl[gact] = 0.0
    for _ in range(300):
        d.qfrc_applied[:] = d.qfrc_bias
        mujoco.mj_step(m, d)
    mid, _ = frame()
    print(f"      抬 {k*15:3d} mm: 抓取点 z={mid[2]*1000:6.1f}  "
          f"物块 z={d.xpos[obj][2]*1000:6.1f}  接触 {contacts()}"
          f"  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f}")

dz = (d.xpos[obj][2] - o0[2]) * 1000
print()
print(f"  {'✅ 成功' if dz > 30 else ('  ⚠️ 微弱' if dz > 5 else '  ❌ 未抓起')}  抬升 {dz:+.1f} mm")
