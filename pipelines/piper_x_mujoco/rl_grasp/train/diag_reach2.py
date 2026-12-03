# -*- coding: utf-8 -*-
"""可达性诊断 v2: 多初值 IK, 找出"夹爪朝下真正能抓到"的区域。"""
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

jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
DOWN = np.array([0.0, 0.0, -1.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def fk(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    ee = 0.5 * (d.xpos[f1] + d.xpos[f2])
    R = d.xmat[l6].reshape(3, 3)
    return ee.copy(), R.copy()


def ik_once(target, q0, iters=400, lam=0.05):
    q = q0.copy()
    for _ in range(iters):
        ee, R = fk(q)
        tool = R[:, 2]      # 夹爪前向 = link6 的 +z
        err = np.concatenate([target - ee, 0.5 * np.cross(tool, DOWN)])
        if np.linalg.norm(err) < 1e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        r_w = ee - d.xpos[l6]
        Jp = jp[:3, dadr] - skew(r_w) @ jr[:3, dadr]
        Jo = jr[:3, dadr]
        J = np.vstack([Jp, 0.5 * Jo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.3, 0.3), lo, hi)
    ee, R = fk(q)
    dp = float(np.linalg.norm(target - ee))
    ang = float(np.degrees(np.arccos(np.clip((R[:, 2]) @ DOWN, -1, 1))))
    return q, dp, ang


def ik(target, n_restart=12, seed=0):
    rng = np.random.default_rng(seed)
    best = (1e9, None, 0.0, 0.0)
    starts = [np.zeros(6)] + [rng.uniform(lo * 0.6, hi * 0.6) for _ in range(n_restart)]
    for q0 in starts:
        q, dp, ang = ik_once(target, q0)
        score = dp + 0.002 * ang
        if score < best[0]:
            best = (score, q, dp, ang)
    return best[1], best[2], best[3]


print("=" * 66)
print("可达性诊断 v2 (多初值 IK, 夹爪朝下)")
print("=" * 66)
print("  桌面 z=0.38, 物块中心 z=0.405, 抓取点取物块上方 45 mm = 0.450")

xs = np.arange(0.20, 0.86, 0.075)
ys = np.arange(-0.30, 0.31, 0.10)
hdr = "   y\\x " + "".join(f"{x:7.3f}" for x in xs)
print(hdr)
reach = []
for y in ys:
    row = f"  {y:5.2f} "
    for x in xs:
        tgt = np.array([x, y, 0.450])
        q, dp, ang = ik(tgt, n_restart=8, seed=int((x + 1) * 100 + y * 10))
        if dp < 0.02 and ang < 20:
            row += "      O "
            reach.append((x, y))
        elif dp < 0.05 and ang < 30:
            row += "      o "
        else:
            row += "      . "
    print(row)
print()
print("  O = 可抓(<20mm,<20°)   o = 勉强   . = 不可达")

if reach:
    ax = np.array(reach)
    print(f"\n  可抓区域: x ∈ [{ax[:,0].min():.3f}, {ax[:,0].max():.3f}], "
          f"y ∈ [{ax[:,1].min():.3f}, {ax[:,1].max():.3f}], 共 {len(reach)} 个点")
else:
    print("\n  没有任何点可抓 —— 需要改任务设定")
