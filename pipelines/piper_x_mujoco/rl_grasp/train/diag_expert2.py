# -*- coding: utf-8 -*-
"""测量夹爪的真实抓取坐标系 + 6D 位姿 IK 的专家轨迹。

抓取坐标系:
    中心 = 两片手指垫片的中点
    工具轴 = link6 的 +z (伸向物块的方向)
    闭合轴 = 两指连线方向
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
gj = m.jnt_qposadr[m.joint("gripper").id]
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))

print("=" * 70)
print("1) 夹爪真实坐标系")
print("=" * 70)
d.qpos[gj] = 0.06
d.ctrl[gact] = 0.06
for _ in range(400):
    mujoco.mj_step(m, d)
p1, p2 = d.xpos[b1].copy(), d.xpos[b2].copy()
mid = 0.5 * (p1 + p2)
closing = (p1 - p2) / np.linalg.norm(p1 - p2)     # 闭合轴 (指1 - 指2)
R6 = d.xmat[l6].reshape(3, 3).copy()
tool = R6[:, 2]                                    # link6 +z = 工具轴
print(f"  指1 位置 {np.round(p1,4)}")
print(f"  指2 位置 {np.round(p2,4)}")
print(f"  中点     {np.round(mid,4)}   两指间距 {np.linalg.norm(p1-p2)*1000:.1f} mm")
print(f"  工具轴(link6 +z) {np.round(tool,3)}")
print(f"  闭合轴           {np.round(closing,3)}")
print(f"  两者点积 {tool @ closing:.3f}  (应接近 0 = 垂直)")

# 手指垫片 geom 的世界位置
for g in range(m.ngeom):
    if m.geom_bodyid[g] in (b1, b2):
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        print(f"  垫片 {nm or g}: 中心 {np.round(d.geom_xpos[g],4)} size={np.round(m.geom_size[g],4)}")

print()
print("=" * 70)
print("2) 6D 位姿 IK 的专家轨迹")
print("=" * 70)

DOWN = np.array([0.0, 0.0, -1.0])
CLOSE_AXIS = np.array([0.0, 1.0, 0.0])            # 闭合轴对准世界 y


def build_R(tool_dir, close_dir):
    z = tool_dir / np.linalg.norm(tool_dir)
    x = close_dir - z * (z @ close_dir)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])              # 列 = 抓取坐标系的三轴


R_tgt = build_R(DOWN, CLOSE_AXIS)
print(f"  目标姿态: 工具轴 {np.round(R_tgt[:,2],2)}, 闭合轴 {np.round(R_tgt[:,1],2)}")


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def grasp_frame():
    """当前抓取点(两指中点)与姿态"""
    p1, p2 = d.xpos[b1], d.xpos[b2]
    mid = 0.5 * (p1 + p2)
    closing = (p1 - p2) / (np.linalg.norm(p1 - p2) + 1e-9)
    R6 = d.xmat[l6].reshape(3, 3)
    tool = R6[:, 2]
    return mid, build_R(tool, closing)


def fk(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return grasp_frame()


def pose_err(p_now, R_now, p_tgt, R_tgt):
    ep = p_tgt - p_now
    Re = R_tgt @ R_now.T
    ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
    if ang < 1e-6:
        eo = np.zeros(3)
    else:
        eo = ang / (2 * np.sin(ang)) * np.array(
            [Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    return ep, eo


def ik6(p_tgt, R_tgt, q0, iters=300, lam=0.03):
    q = q0.copy()
    for _ in range(iters):
        p, R = fk(q)
        ep, eo = pose_err(p, R, p_tgt, R_tgt)
        err = np.concatenate([ep, 0.35 * eo])
        if np.linalg.norm(err) < 2e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        mid, _ = grasp_frame()
        Jp = jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr]
        J = np.vstack([Jp, 0.35 * jr[:3, dadr]])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.25, 0.25), lo, hi)
    p, R = fk(q)
    ep, eo = pose_err(p, R, p_tgt, R_tgt)
    return q, float(np.linalg.norm(ep)), float(np.degrees(np.linalg.norm(eo)))


def run(q_arm, q_grip, n):
    d.ctrl[acts] = q_arm
    d.ctrl[gact] = q_grip
    for _ in range(n):
        mujoco.mj_step(m, d)


def goto(p_tgt, R_tgt, q0, q_grip, rounds=5, steps=350):
    q = q0
    for k in range(rounds):
        q, dp, da = ik6(p_tgt, R_tgt, q)
        run(q, q_grip, steps)
        p_now, _ = grasp_frame()
        e = p_tgt - p_now
        if np.linalg.norm(e) < 0.004:
            break
        p_tgt = p_tgt + e * 1.0      # 用实测误差补偿
    return q, p_now, np.linalg.norm(e)


mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
o0 = d.xpos[obj].copy()
print(f"  物块 {np.round(o0,3)}  (直径 {m.geom_size[[g for g in range(m.ngeom) if m.geom_bodyid[g]==obj][0]][0]*2000:.0f} mm)")

p_grasp = np.array([o0[0], o0[1], o0[2]])
p_pre = p_grasp + np.array([0, 0, 0.12])

q, _, _ = ik6(p_pre, R_tgt, np.zeros(6))
q, p_now, e1 = goto(p_pre, R_tgt, q, 0.09)
print(f"  预备位: 抓取点 {np.round(p_now,4)}  误差 {e1*1000:.1f} mm")

q, p_now, e2 = goto(p_grasp, R_tgt, q, 0.09)
print(f"  抓取位: 抓取点 {np.round(p_now,4)}  误差 {e2*1000:.1f} mm")
print(f"          两指间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f} mm")
nc = sum(1 for i in range(d.ncon)
         if {d.contact[i].geom1, d.contact[i].geom2} & {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1,b2)}
         and {d.contact[i].geom1, d.contact[i].geom2} & {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj})
print(f"          手指-物块接触 {nc}")

run(q, 0.0, 700)
print(f"  闭合后: 两指间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f} mm"
      f"   物块高度 {d.xpos[obj][2]*1000:.1f}")

q_up = q.copy()
q_up[1] += np.radians(22)
run(q_up, 0.0, 900)
dz = (d.xpos[obj][2] - o0[2]) * 1000
print(f"  抬起后: 物块高度 {d.xpos[obj][2]*1000:.1f}   ")
print()
print(f"  {'✅ 成功' if dz > 30 else ('⚠️ 只抬了' if dz > 5 else '❌ 失败')}  抬升 {dz:.1f} mm")
