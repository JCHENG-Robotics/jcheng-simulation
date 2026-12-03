# -*- coding: utf-8 -*-
"""抓取视频 v3: 左=主相机(策略看到的) 右=侧视(人看的)。

物块放在随机位置, 验证不是"只有摆正中间才能抓"。
"""
import os
import sys

import cv2
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import vision_config as C  # noqa

import mujoco  # noqa: E402

VW, VH = 600, 400
FPS = 25
SUB = 40
OUT = os.environ.get("OUT", "/tmp/grasp_v3.mp4")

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
for i, a in enumerate(acts):
    m.actuator_ctrlrange[a] = [lo[i], hi[i]]
l6 = m.body("link6").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id
oq = m.jnt_qposadr[m.joint("target_free").id]
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
pads = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
        and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
fg = set(pads)
og = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
cam_main = m.camera("main_cam").id


def tcp():
    return np.mean([d.geom_xpos[g] for g in pads], axis=0)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def ik(p, R, q0, iters=600, lam=0.03, w=0.4):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        c = tcp()
        Rn = d.xmat[l6].reshape(3, 3).copy()
        ep = p - c
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re)-1)/2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2,1]-Re[1,2], Re[0,2]-Re[2,0], Re[1,0]-Re[0,1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr] - skew(c - d.xpos[l6]) @ jr[:3, dadr],
                       w*jr[:3, dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2*np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0.0])
    x -= z*(z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


RNG = np.random.default_rng(7)
Rt = R_tgt()


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(8)]:
        q = ik(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        dp = np.linalg.norm(p - tcp())
        Rn = d.xmat[l6].reshape(3, 3)
        da = np.degrees(np.arccos(np.clip((np.trace(R @ Rn.T)-1)/2, -1, 1)))
        if best is None or dp + 0.0005*da < best[0]:
            best = (dp + 0.0005*da, q, dp, da)
    return best[1], best[2], best[3]


cam_side = mujoco.MjvCamera()
cam_side.lookat[:] = [0.47, 0.0, 0.46]
cam_side.distance = 0.6
cam_side.azimuth = 145.0
cam_side.elevation = -8.0

ren = mujoco.Renderer(m, VH, VW)
frames = []


def grab():
    ren.update_scene(d, camera=cam_main)
    a = ren.render().copy()
    ren.update_scene(d, cam_side)
    b = ren.render().copy()
    frames.append(np.hstack([a, b]))


def step():
    for _ in range(SUB):
        mujoco.mj_step(m, d)


def interp(qa, qb, n, g0, g1):
    for i in range(n):
        s = 0.5 - 0.5*np.cos(np.pi*i/max(n-1, 1))
        d.ctrl[acts] = (1-s)*qa + s*qb
        d.ctrl[gact] = (1-s)*g0 + s*g1
        step()
        grab()


def hold(n):
    for _ in range(n):
        step()
        grab()


def nc():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & fg)
               and ({d.contact[i].geom1, d.contact[i].geom2} & og))


print("=" * 60)
print("抓取视频 v3 (左=主相机 / 右=侧视)")
print("=" * 60)
mujoco.mj_resetData(m, d)
# 随机位置（不是正中间）
X, Y = 0.472, 0.028
d.qpos[oq:oq+3] = [X, Y, 0.405]
d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(120):
    step()
o0 = d.xpos[obj].copy()
print(f"  物块随机位置: {np.round(o0,4)}  (不是桌子正中间)")

d.ctrl[acts] = np.zeros(6)
d.ctrl[gact] = 0.1
q_pre, e1, a1 = ik_multi(o0 + np.array([0, 0, 0.12]), Rt, np.zeros(6))
q_g, e2, a2 = ik_multi(o0, Rt, q_pre)
q_l, e3, a3 = ik_multi(o0 + np.array([0, 0, 0.14]), Rt, q_g)
print(f"  IK 位置残差: {e1*1000:.1f}/{e2*1000:.1f}/{e3*1000:.1f} mm")

hold(15)
interp(np.zeros(6), q_pre, 30, 0.1, 0.1)
hold(10)
interp(q_pre, q_g, 35, 0.1, 0.1)
print(f"  到位: 接触 {nc()}")
interp(q_g, q_g, 30, 0.1, 0.0)
print(f"  闭合: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.1f} mm  接触 {nc()}")
interp(q_g, q_l, 45, 0.0, 0.0)
lift = (d.xpos[obj][2]-o0[2])*1000
print(f"  抬起: {lift:+.1f} mm")
hold(55)
lift2 = (d.xpos[obj][2]-o0[2])*1000
print(f"  保持 2.2 秒: {lift2:+.1f} mm   {'✅ 成功' if lift2 > 60 else '❌'}")
ren.close()

vw = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (VW*2, VH))
for f in frames:
    vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release()
print(f"  {len(frames)} 帧 -> {OUT}")
