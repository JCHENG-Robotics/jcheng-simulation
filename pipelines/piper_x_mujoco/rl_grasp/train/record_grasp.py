# -*- coding: utf-8 -*-
"""录制抓取轨迹视频。

流程: 初始 -> 开爪 -> 移到物块上方 -> 下降 -> 闭合 -> 抬起
输出: /tmp/grasp.mp4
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

W, H = 720, 540
FPS = 25
SUB = 40                      # 每帧推进的物理步数 (40 ms -> 实时)
OUT = os.environ.get("OUT", "/tmp/grasp.mp4")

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


def R_down():
    z = np.array([0.0, 0.0, -1.0])
    # 闭合轴 = link6 的 x 轴。圆柱轴沿世界 x, 所以闭合轴要沿世界 y
    x = np.array([0.0, 1.0, 0])
    x -= z * (z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p_tgt, R_t, q0, iters=400, lam=0.02, w=0.5):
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
    for q0 in [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(8)]:
        q = ik6(p, R_t, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, R = frame()
        dp = np.linalg.norm(p - mid)
        da = np.degrees(np.arccos(np.clip((np.trace(R_t @ R.T) - 1) / 2, -1, 1)))
        sc = dp + 0.001 * da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


def nc():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & f_geoms)
               and ({d.contact[i].geom1, d.contact[i].geom2} & o_geoms))


# ---- 相机 ----
cam = mujoco.MjvCamera()
cam.lookat[:] = [0.45, 0.0, 0.44]
cam.distance = 0.42
cam.azimuth = 135.0
cam.elevation = -6.0
renderer = mujoco.Renderer(m, H, W)
frames = []


def grab_frame():
    renderer.update_scene(d, cam)
    frames.append(renderer.render().copy())


def step(subs=SUB):
    for _ in range(subs):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def interp(q_a, q_b, n, g_from, g_to):
    """关节空间线性插值 + 夹爪同步"""
    for i in range(n):
        s = i / max(n - 1, 1)
        s = 0.5 - 0.5 * np.cos(np.pi * s)          # 余弦缓动
        q = (1 - s) * q_a + s * q_b
        d.ctrl[acts] = q
        d.ctrl[gact] = (1 - s) * g_from + s * g_to
        step()
        grab_frame()


print("=" * 60)
print("录制抓取轨迹")
print("=" * 60)
mujoco.mj_resetData(m, d)
X = 0.45
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(60):
    step()
o0 = d.xpos[obj].copy()
print(f"  物块 {np.round(o0,4)}")

Rt = R_down()
q0 = np.zeros(6)
d.ctrl[acts] = q0
d.ctrl[gact] = 0.09

p_grasp = np.array([X, 0.0, o0[2] - 0.005])
p_pre = p_grasp + np.array([0, 0, 0.14])
q_pre, dp1, da1 = ik_multi(p_pre, Rt, q0)
q_g, dp2, da2 = ik_multi(p_grasp, Rt, q_pre)
q_lift, dp3, da3 = ik_multi(p_grasp + np.array([0, 0, 0.14]), Rt, q_g)
print(f"  IK: 预备 {dp1*1000:.1f}mm/{da1:.1f}°  抓取 {dp2*1000:.1f}mm/{da2:.1f}°"
      f"  抬起 {dp3*1000:.1f}mm/{da3:.1f}°")

# 1) 静止
d.ctrl[acts] = q0
d.ctrl[gact] = 0.09
for _ in range(30):
    step()
    grab_frame()

# 2) 移到预备位
interp(q0, q_pre, 45, 0.09, 0.09)
print(f"  到预备位: 接触 {nc()}")

# 3) 下降
interp(q_pre, q_g, 40, 0.09, 0.09)
print(f"  到抓取位: 接触 {nc()}  物块 z {d.xpos[obj][2]*1000:.1f}")

# 4) 闭合
interp(q_g, q_g, 35, 0.09, 0.0)
sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
print(f"  闭合后: 间距 {sp:.1f}mm  接触 {nc()}")

# 5) 抬起
interp(q_g, q_lift, 55, 0.0, 0.0)
dz = (d.xpos[obj][2] - o0[2]) * 1000
print(f"  抬起后: 物块抬升 {dz:+.1f} mm  接触 {nc()}")

renderer.close()

fourcc = cv2.VideoWriter_fourcc(*"mp4v")
vw = cv2.VideoWriter(OUT, fourcc, FPS, (W, H))
for f in frames:
    vw.write(cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
vw.release()
print(f"\n  写入 {len(frames)} 帧 -> {OUT}")
print(f"  {'✅ 抓起来了' if dz > 30 else '❌ 没抓起来'}")
