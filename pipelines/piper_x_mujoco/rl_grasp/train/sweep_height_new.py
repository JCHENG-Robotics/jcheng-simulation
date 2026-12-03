# -*- coding: utf-8 -*-
"""用当前（用户改过的）模型扫抓取高度：哪一档能夹住。"""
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
fg = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
      and m.geom_contype[g] != 0}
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
                       0.5 * jr[:3, dadr]])
        err = np.concatenate([ep, 0.5 * eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


RNG = np.random.default_rng(0)


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(5)]:
        q = ik6(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, _ = frame()
        dp = float(np.linalg.norm(p - mid))
        if best is None or dp < best[0]:
            best = (dp, q)
    return best[1], best[0]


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


def pad_span():
    zs, ys = [], []
    for g in fg:
        c, h = d.geom_xpos[g], m.geom_size[g]
        zs += [c[2] - h[2], c[2] + h[2]]
        ys += [c[1] - h[1], c[1] + h[1]]
    return min(zs), max(zs), min(ys), max(ys)


Rt = R_tgt()
X = 0.45
print("=" * 78)
print("抓取高度扫描（当前模型）")
print("=" * 78)
print(f"  {'目标z':>7}{'误差':>8}{'垫片z范围':>16}{'闭合间距':>10}{'接触':>6}{'抬升':>10}")

best = None
for gz in (0.360, 0.375, 0.390, 0.405, 0.420, 0.435, 0.450):
    mujoco.mj_resetData(m, d)
    d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
    d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    stepn(60)
    o0 = d.xpos[obj].copy()

    d.ctrl[acts] = np.zeros(6)
    d.ctrl[gact] = 0.1
    stepn(60)

    p_g = np.array([X, 0.0, gz])
    q_pre, e1 = ik_multi(p_g + np.array([0, 0, 0.12]), Rt, np.zeros(6))
    q_g, e2 = ik_multi(p_g, Rt, q_pre)
    q_l, e3 = ik_multi(p_g + np.array([0, 0, 0.12]), Rt, q_g)

    interp(np.zeros(6), q_pre, 20, 0.1, 0.1)
    interp(q_pre, q_g, 25, 0.1, 0.1)
    zmin, zmax, ymin, ymax = pad_span()
    interp(q_g, q_g, 25, 0.1, 0.0)
    sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
    c = nc()
    interp(q_g, q_l, 30, 0.0, 0.0)
    lift = (d.xpos[obj][2] - o0[2]) * 1000
    flag = "✅" if lift > 60 else ("~" if lift > 10 else "")
    print(f"  {gz*1000:7.0f}{e2*1000:7.1f}{zmin*1000:8.0f}~{zmax*1000:<7.0f}"
          f"{sp:10.1f}{c:6}{lift:10.1f} {flag}")
    if best is None or lift > best[1]:
        best = (gz, lift)

print()
print(f"  最佳: z={best[0]*1000:.0f} mm, 抬升 {best[1]:.1f} mm"
      if best[1] > 10 else "  没有任何高度能抓住")
