# -*- coding: utf-8 -*-
"""抓取录像 v2: 双视角并排 + 抬起后停顿保持。

左: 侧视 45°   右: 正视(沿 -x)
输出: /tmp/grasp4.mp4
"""
import os
import sys

import cv2
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C  # noqa

VW, VH = 480, 400
FPS = 25
SUB = 40
OUT = os.environ.get("OUT", "/tmp/grasp5.mp4")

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
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}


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


def ik6(p_tgt, R_t, q0, iters=350, lam=0.02, w=0.5):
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
    return q


RNG = np.random.default_rng(0)


def ik_multi(p, R_t, q_hint):
    best = None
    for q0 in [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(6)]:
        q = ik6(p, R_t, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, _ = frame()
        dp = float(np.linalg.norm(p - mid))
        if best is None or dp < best[0]:
            best = (dp, q)
    return best[1], best[0]


def nc():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & f_geoms)
               and ({d.contact[i].geom1, d.contact[i].geom2} & o_geoms))


camA = mujoco.MjvCamera()
camA.lookat[:] = [0.45, 0.0, 0.47]
camA.distance = 0.55
camA.azimuth = 140.0
camA.elevation = -8.0

camB = mujoco.MjvCamera()
camB.lookat[:] = [0.45, 0.0, 0.47]
camB.distance = 0.55
camB.azimuth = 45.0
camB.elevation = -8.0

renderer = mujoco.Renderer(m, VH, VW)
frames = []


def grab():
    renderer.update_scene(d, camA)
    a = renderer.render().copy()
    renderer.update_scene(d, camB)
    b = renderer.render().copy()
    frames.append(np.hstack([a, b]))


def step():
    for _ in range(SUB):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def interp(qa, qb, n, g0, g1):
    for i in range(n):
        s = i / max(n - 1, 1)
        s = 0.5 - 0.5 * np.cos(np.pi * s)
        d.ctrl[acts] = (1 - s) * qa + s * qb
        d.ctrl[gact] = (1 - s) * g0 + s * g1
        step()
        grab()


def hold(n):
    for _ in range(n):
        step()
        grab()


print("=" * 56)
print("抓取录像 v2 (双视角)")
print("=" * 56)
mujoco.mj_resetData(m, d)
X = 0.45
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(60):
    step()
o0 = d.xpos[obj].copy()

# 夹爪刚度提高到 600 (实验证明 600 比 200 略稳, 1500 会夹穿)
# 接触刚度: 0.002 (实验证明能把下滑从 9mm 降到 1.5mm)
for g in list(f_geoms) + list(o_geoms):
    m.geom_solref[g][0] = 0.002
    m.geom_solimp[g][:3] = (0.95, 0.99, 0.001)

GK = float(os.environ.get("GK", "600"))
m.actuator_gainprm[gact][0] = GK
m.actuator_biasprm[gact][1] = -GK

Rt = R_tgt()
q0 = np.zeros(6)
d.ctrl[acts] = q0
d.ctrl[gact] = 0.09

p_grasp = np.array([X, 0.0, o0[2] - 0.020])   # 下探 20mm: 接触点移到圆柱最宽处
q_pre, e1 = ik_multi(p_grasp + np.array([0, 0, 0.14]), Rt, q0)
q_g, e2 = ik_multi(p_grasp, Rt, q_pre)
q_lift, e3 = ik_multi(p_grasp + np.array([0, 0, 0.14]), Rt, q_g)
print(f"  IK 残差: 预备 {e1*1000:.1f} / 抓取 {e2*1000:.1f} / 抬起 {e3*1000:.1f} mm")

hold(20)                      # 静止
interp(q0, q_pre, 30, 0.09, 0.09)
hold(10)
interp(q_pre, q_g, 35, 0.09, 0.09)
print(f"  到位: 接触 {nc()}  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f} mm")
interp(q_g, q_g, 35, 0.09, 0.0)
sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
print(f"  闭合: 间距 {sp:.1f} mm  接触 {nc()}")
interp(q_g, q_lift, 50, 0.0, 0.0)
dz = (d.xpos[obj][2] - o0[2]) * 1000
print(f"  抬起: {dz:+.1f} mm  接触 {nc()}")
hold(60)                      # 保持 2.4 秒
dz2 = (d.xpos[obj][2] - o0[2]) * 1000
print(f"  保持后: {dz2:+.1f} mm  接触 {nc()}")
renderer.close()

vw = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (VW * 2, VH))
for f in frames:
    vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release()
print(f"\n  {len(frames)} 帧 -> {OUT}")
print(f"  {'✅ 稳定抓住' if dz2 > 30 else '❌ 掉落了'}")
