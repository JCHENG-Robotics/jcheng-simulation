# -*- coding: utf-8 -*-
"""垂直抓取的可达性: 不同 x 位置, 夹爪能否垂直朝下对准物块。"""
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
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
DOWN = np.array([0.0, 0.0, -1.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_tgt_tool(down):
    z = down / np.linalg.norm(down)
    x = np.array([1.0, 0, 0]) - z * z[0]
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p_tgt, R_t, q0, iters=500, lam=0.02, w=0.5):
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
    ang = np.degrees(np.arccos(np.clip((R_t @ R.T)[0, 0], -1, 1)))
    ang = np.degrees(np.arccos(np.clip((np.trace(R_t @ R.T) - 1) / 2, -1, 1)))
    return q, float(np.linalg.norm(p_tgt - mid)), float(ang)


R_t = R_tgt_tool(DOWN)
print("=" * 66)
print("垂直朝下抓取的可达性")
print("=" * 66)
print(f"  {'x':>6}{'位置误差':>11}{'姿态误差':>11}  判定")
rng = np.random.default_rng(0)
for x in (0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.65):
    best = None
    for trial in range(6):
        q0 = np.zeros(6) if trial == 0 else rng.uniform(lo * 0.7, hi * 0.7)
        q, dp, da = ik6(np.array([x, 0.0, 0.407]), R_t, q0)
        sc = dp + 0.001 * da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    _, q, dp, da = best
    ok = "✅ 可垂直抓" if (dp < 0.02 and da < 15) else ("~ 勉强" if dp < 0.05 and da < 30 else "❌ 不可")
    print(f"  {x:>6.2f}{dp*1000:>10.1f}mm{da:>10.1f}°  {ok}")
print(f"\n  臂底座 x = 0.0585, 指尖最远 0.933 m")
