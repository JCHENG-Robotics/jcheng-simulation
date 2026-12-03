# -*- coding: utf-8 -*-
"""测量手指垫片网格的真实包围盒, 并据此生成 box 碰撞体做抓取测试。

步骤:
  1. 编译模型, 取 mesh 顶点, 变换到手指 body 坐标系, 算包围盒
  2. 用 MjSpec 复制场景: 关闭 mesh 碰撞, 在同位置加 box 碰撞体
  3. 跑抓取流程, 看能否夹住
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

PADS = ("gripper_link1", "gripper_link2")

# ---------------------------------------------------------------- 1) 量尺寸
m0 = mujoco.MjModel.from_xml_path(C.SCENE)
d0 = mujoco.MjData(m0)
mujoco.mj_forward(m0, d0)

print("=" * 68)
print("1) 垫片网格测量 (在各自 body 坐标系下)")
print("=" * 68)
info = {}
for g in range(m0.ngeom):
    bn = mujoco.mj_id2name(m0, mujoco.mjtObj.mjOBJ_BODY, m0.geom_bodyid[g]) or ""
    if bn not in PADS:
        continue
    if m0.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
        continue
    mid = m0.geom_dataid[g]
    adr, num = m0.mesh_vertadr[mid], m0.mesh_vertnum[mid]
    v = m0.mesh_vert[adr:adr + num].reshape(-1, 3)      # 网格局部坐标
    # geom 局部 -> body
    Rs = np.zeros(9)
    mujoco.mju_quat2Mat(Rs, m0.geom_quat[g])
    Rs = Rs.reshape(3, 3)
    vb = v @ Rs.T + m0.geom_pos[g]
    lo, hi = vb.min(0), vb.max(0)
    ctr, half = (lo + hi) / 2, (hi - lo) / 2
    print(f"\n  {bn} (geom {g}, mesh id {mid}, {num} 顶点)")
    print(f"    geom pos  = {np.round(m0.geom_pos[g], 4)}")
    print(f"    geom quat = {np.round(m0.geom_quat[g], 4)}")
    print(f"    body 系包围盒: 中心 {np.round(ctr,4)}  半尺寸 {np.round(half,4)}")
    print(f"                   尺寸 {np.round(half*2000,1)} mm")
    info[bn] = (ctr.copy(), half.copy())

# 两片垫片间距（张开时）
d0.qpos[m0.jnt_qposadr[m0.joint("gripper").id]] = 0.09
mujoco.mj_forward(m0, d0)
b1, b2 = m0.body("gripper_link1").id, m0.body("gripper_link2").id
p1, p2 = d0.xpos[b1], d0.xpos[b2]
print(f"\n  张开 90mm 时: 指1 {np.round(p1,4)}  指2 {np.round(p2,4)}"
      f"  间距 {np.linalg.norm(p1-p2)*1000:.1f} mm")
print(f"  两指沿 {np.round((p1-p2)/np.linalg.norm(p1-p2),3)} 方向分开")

# ---------------------------------------------------------------- 2) 造模型
spec = mujoco.MjSpec.from_file(C.SCENE)
n_box = 0
for g in spec.geoms:
    bn = g.parent.name if getattr(g, "parent", None) is not None else ""
    if bn in PADS and g.type == mujoco.mjtGeom.mjGEOM_MESH:
        ctr, half = info[bn]
        g.contype = 0
        g.conaffinity = 0                  # 关掉 mesh 碰撞
        nb = g.parent.add_geom()
        nb.name = bn + "_boxcol"
        nb.type = mujoco.mjtGeom.mjGEOM_BOX
        nb.size = half
        nb.pos = ctr
        nb.friction = np.array([0.8, 0.02, 0.001])
        nb.condim = 4
        nb.rgba = np.array([1.0, 0.0, 0.0, 0.3])
        nb.group = 3
        n_box += 1
print(f"\n  -> 加了 {n_box} 个 box 碰撞体 (红色半透明)")
m = spec.compile()
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

# 张开确认没互相撞
d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = 0.09
d.ctrl[m.actuator("act_gripper").id] = 0.09
for _ in range(500):
    mujoco.mj_step(m, d)
sp = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
print(f"  张开测试: 指间距 {sp:.1f} mm  (应 ~90)")

# ---------------------------------------------------------------- 3) 抓取
JN = [f"joint{i}" for i in range(1, 7)]
qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JN])
dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JN])
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
acts = [m.actuator(f"act_{j}").id for j in JN]
gact = m.actuator("act_gripper").id
l6 = m.body("link6").id
obj = m.body("target").id
jp = np.zeros((3, m.nv))
jr = np.zeros((3, m.nv))
f_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)}
o_geoms = {g for g in range(m.ngeom) if m.geom_bodyid[g] == obj}
DOWN = np.array([0.0, 0.0, -1.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_tgt(down=DOWN):
    z = down / np.linalg.norm(down)
    x = np.array([1.0, 0, 0]) - z * z[0]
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
    mid, R = frame()
    ang = np.degrees(np.arccos(np.clip((np.trace(R_t @ R.T) - 1) / 2, -1, 1)))
    return q, float(np.linalg.norm(p_tgt - mid)), float(ang)


RNG = np.random.default_rng(0)


def ik_multi(p, R_t, q_hint):
    best = None
    for q0 in [q_hint, np.zeros(6)] + [RNG.uniform(lo * 0.7, hi * 0.7) for _ in range(8)]:
        q, dp, da = ik6(p, R_t, q0)
        sc = dp + 0.001 * da
        if best is None or sc < best[0]:
            best = (sc, q, dp, da)
    return best[1], best[2], best[3]


def run(qa, qg, n=350):
    d.ctrl[acts] = qa
    d.ctrl[gact] = qg
    for _ in range(n):
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)


def contacts():
    return sum(1 for i in range(d.ncon)
               if ({d.contact[i].geom1, d.contact[i].geom2} & f_geoms)
               and ({d.contact[i].geom1, d.contact[i].geom2} & o_geoms))


print("\n" + "=" * 68)
print("2) 抓取测试 (box 碰撞体)")
print("=" * 68)
mujoco.mj_resetData(m, d)
oq = m.jnt_qposadr[m.joint("target_free").id]
X = float(os.environ.get("OBJ_X", "0.45"))
d.qpos[oq:oq + 3] = [X, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
o0 = d.xpos[obj].copy()
print(f"  物块 {np.round(o0,3)}")

Rt = R_tgt()
run(np.zeros(6), 0.09, 300)
q, dp, da = ik_multi(o0 + np.array([0, 0, 0.12]), Rt, np.zeros(6))
run(q, 0.09, 400)
q, dp, da = ik_multi(o0, Rt, q)
run(q, 0.09, 500)
mid, R = frame()
print(f"  抓取位: 误差 {np.linalg.norm(o0-mid)*1000:.1f} mm  姿态 {da:.1f}°"
      f"  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:.0f}")

for g in (0.06, 0.03, 0.0):
    run(q, g, 350)
    print(f"  闭合 {g*1000:4.0f}: 间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:5.1f}"
          f"  接触 {contacts()}  物块 z {d.xpos[obj][2]*1000:.1f}")

qq = q
for k in range(1, 7):
    qq, dp, da = ik_multi(o0 + np.array([0, 0, 0.02 * k]), Rt, qq)
    run(qq, 0.0, 300)
    print(f"  抬 {k*20:3d} mm: 物块 z {d.xpos[obj][2]*1000:6.1f}  接触 {contacts()}"
          f"  间距 {np.linalg.norm(d.xpos[b1]-d.xpos[b2])*1000:3.0f}")

dz = (d.xpos[obj][2] - o0[2]) * 1000
print(f"\n  {'✅ 抓起' if dz > 30 else '❌ 未抓起'}  抬升 {dz:+.1f} mm")
