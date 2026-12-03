# -*- coding: utf-8 -*-
"""渲染两种抓取姿态对比图。

方案 A: 工具轴竖直向下, 手指沿圆柱直径方向闭合 (从上方扣住中段)
方案 B: 工具轴水平沿圆柱轴向, 手指沿直径闭合 (从侧面伸进去夹中段)
方案 C: 工具轴水平垂直圆柱轴向, 手指上下闭合 (从正面抱夹)
每个方案输出: 侧视 + 俯视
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


def tcp():
    return np.mean([d.geom_xpos[g] for g in pads], axis=0)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def ik(p, R, q0, iters=800, lam=0.03, w=0.4):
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


RNG = np.random.default_rng(0)


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(10)]:
        q = ik(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        dp = np.linalg.norm(p - tcp())
        Rn = d.xmat[l6].reshape(3, 3)
        da = np.degrees(np.arccos(np.clip((np.trace(R @ Rn.T)-1)/2, -1, 1)))
        if best is None or dp + 0.0005*da < best[0]:
            best = (dp + 0.0005*da, q, dp, da)
    return best[1], best[2], best[3]


def rot_from(z_dir, x_hint):
    """构造旋转矩阵: 第三列 = z_dir (工具轴), 第一列 ≈ x_hint (闭合轴)"""
    z = np.asarray(z_dir, float)
    z /= np.linalg.norm(z)
    x = np.asarray(x_hint, float)
    x = x - z*(z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


VW, VH = 520, 400
ren = mujoco.Renderer(m, VH, VW)

# 圆柱: 轴线沿世界 x, 中心 (0.45, 0, 0.405)
# 方案 A: 工具轴 -z (向下), 闭合轴 y (垂直圆柱轴)  → 从上扣住中段
# 方案 B: 工具轴 -x (沿圆柱轴, 从 +x 端伸入), 闭合轴 y → 从端面方向接近
# 方案 C: 工具轴 -y (从侧面伸入), 闭合轴 z (上下) → 从侧面抱夹
PLANS = {
    "A_tool_down": (np.array([0.0, 0.0, -1.0]), np.array([0.0, 1.0, 0.0])),
    "B_tool_along_axis": (np.array([-1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])),
    "C_tool_from_side": (np.array([0.0, -1.0, 0.0]), np.array([0.0, 0.0, 1.0])),
}

cam_side = mujoco.MjvCamera()
cam_side.lookat[:] = [0.45, 0.0, 0.44]
cam_side.distance = 0.5
cam_side.azimuth = 150.0
cam_side.elevation = -5.0
cam_top = mujoco.MjvCamera()
cam_top.lookat[:] = [0.45, 0.0, 0.42]
cam_top.distance = 0.55
cam_top.azimuth = 90.0
cam_top.elevation = -80.0

rows = []
for name, (zd, xh) in PLANS.items():
    mujoco.mj_resetData(m, d)
    d.qpos[oq:oq+3] = [0.45, 0.0, 0.405]
    d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    d.ctrl[acts] = np.zeros(6)
    d.ctrl[gact] = 0.1
    for _ in range(300):
        mujoco.mj_step(m, d)

    R = rot_from(zd, xh)
    q, dp, da = ik_multi(np.array([0.45, 0.0, 0.405]), R, np.zeros(6))
    for _ in range(600):
        d.ctrl[acts] = q
        d.ctrl[gact] = 0.1
        mujoco.mj_step(m, d)

    # 实际闭合轴 / 工具轴
    R6 = d.xmat[l6].reshape(3, 3)
    close_ax = R6[:, 0]
    tool_ax = R6[:, 2]
    print(f"{name}: IK {dp*1000:.1f}mm/{da:.0f}°  闭合轴 {np.round(close_ax,2)}"
          f"  工具轴 {np.round(tool_ax,2)}  |闭合轴·圆柱轴|={abs(close_ax[0]):.2f}")

    ren.update_scene(d, cam_side)
    a = ren.render().copy()
    ren.update_scene(d, cam_top)
    b = ren.render().copy()
    rows.append(np.hstack([a, b]))

ren.close()
img = np.vstack(rows)
out = "/tmp/grasp_plans.png"
cv2.imwrite(out, cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
print("->", out)
print("上面三行依次: A 工具向下 / B 工具沿轴向 / C 工具从侧面")
print("左=侧视  右=俯视")
