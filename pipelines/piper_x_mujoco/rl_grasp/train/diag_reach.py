# -*- coding: utf-8 -*-
"""可达性诊断：阻尼最小二乘 IK + 可达区域扫描。

回答两个问题:
    1. 机械臂能不能以"夹爪朝下"的姿态够到物块?
    2. 桌面上哪些位置是可抓的?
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

l6 = m.body("link6").id
f1 = m.body("gripper_link1").id
f2 = m.body("gripper_link2").id

mujoco.mj_forward(m, d)
r_local = 0.5 * (d.xpos[f1] + d.xpos[f2]) - d.xpos[l6]      # 指尖相对 link6


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def fk(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    ee = 0.5 * (d.xpos[f1] + d.xpos[f2])
    R = d.xmat[l6].reshape(3, 3)
    return ee.copy(), R.copy()


def ik(target, q0=None, down=(0, 0, -1.0), iters=300, lam=0.08, verbose=False):
    q = np.zeros(6) if q0 is None else q0.copy()
    down = np.array(down, dtype=float)
    best = (1e9, q.copy())
    jp = np.zeros((3, m.nv))
    jr = np.zeros((3, m.nv))
    for it in range(iters):
        ee, R = fk(q)
        tool = -R[:, 2]
        ep = target - ee
        eo = np.cross(tool, down)               # 朝向误差
        err = np.concatenate([ep, 0.3 * eo])
        n = np.linalg.norm(err)
        if n < best[0]:
            best = (n, q.copy())
        if n < 1e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        r_w = ee - d.xpos[l6]
        Jp = jp[:3, dadr] - skew(r_w) @ jr[:3, dadr]
        Jo = jr[:3, dadr]
        J = np.vstack([Jp, 0.3 * Jo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.2, 0.2), lo, hi)
    ee, R = fk(q)
    dp = np.linalg.norm(target - ee)
    ang = np.degrees(np.arccos(np.clip((-R[:, 2]) @ down, -1, 1)))
    return q, dp, ang


print("=" * 64)
print("可达性诊断")
print("=" * 64)

# ---- 单个目标点 ----
obj = np.array([0.65, 0.0, 0.405])
for dz in (0.065, 0.045):
    tgt = obj + np.array([0, 0, dz])
    q, dp, ang = ik(tgt)
    ok = "✓ 可达" if (dp < 0.02 and ang < 20) else "✗ 不可达"
    print(f"  目标是 {np.round(tgt,3)}: 偏差 {dp*1000:6.1f} mm, 朝向 {ang:5.1f}°, {ok}")
    if dp < 0.02 and ang < 20:
        print(f"      关节解: {np.round(q, 3)}")

# ---- 扫描可达区域 ----
print()
hdr = "     y/x" + "".join(f"{x:>7.2f}" for x in np.arange(0.25, 0.86, 0.10))
print(hdr)
for y in np.arange(-0.25, 0.26, 0.10):
    row = f"  {y:>6.2f}"
    for x in np.arange(0.25, 0.86, 0.10):
        tgt = np.array([x, y, 0.405 + 0.065])
        q, dp, ang = ik(tgt, iters=200)
        row += "      ✓" if (dp < 0.03 and ang < 25) else ("      ~" if dp < 0.06 else "      ✗")
    print(row)
print()
print("  ✓ = 可抓(偏差<30mm, 朝向<25°)   ~ = 勉强   ✗ = 不可达")
