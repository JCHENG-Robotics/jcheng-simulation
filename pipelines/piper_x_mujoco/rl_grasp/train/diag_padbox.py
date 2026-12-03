# -*- coding: utf-8 -*-
"""验证假设: 手指垫片用网格做碰撞体, 凸包不可靠导致夹不住。

做法(纯内存, 不改文件): 用 MjSpec 把垫片碰撞体从 mesh 换成 box, 再跑抓取。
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

USE_BOX = os.environ.get("BOX_PAD", "1") == "1"


def build():
    spec = mujoco.MjSpec.from_file(C.SCENE)
    pads = []
    for g in spec.geoms:
        bn = g.parent.name if getattr(g, "parent", None) is not None else ""
        if bn in ("gripper_link1", "gripper_link2", "gripper_link1_R", "gripper_link2_R"):
            pads.append(g)
    print(f"  找到垫片 geom {len(pads)} 个")
    for g in pads:
        print(f"    body={g.parent.name} type={g.type} size={np.round(g.size,4)}"
              f" mesh={getattr(g,'meshname','')}")
    if USE_BOX:
        for g in pads:
            g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.meshname = ""
            # 垫片实测尺寸 26 x 58 x 105 mm 的半尺寸
            g.size = np.array([0.013, 0.029, 0.0525])
        print("  -> 已把垫片换成 box 碰撞体")
    return spec.compile()


m = build()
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


def spacing():
    return float(np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000)


print("=" * 68)
print(f"抓取测试  (垫片碰撞体 = {'BOX' if USE_BOX else 'MESH'})")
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
print(f"  到抓取位: 误差 {np.linalg.norm(o0-mid)*1000:.1f} mm  姿态 {da:.1f}°"
      f"  间距 {spacing():.0f}  接触 {contacts()}")

for g in (0.06, 0.03, 0.0):
    run(q, g, 350)
    print(f"  闭合 {g*1000:4.0f}: 间距 {spacing():5.1f}  接触 {contacts()}  物块 z {d.xpos[obj][2]*1000:.1f}")

qq = q
for k in range(1, 7):
    qq, dp, da = ik_multi(o0 + np.array([0, 0, 0.02 * k]), Rt, qq)
    run(qq, 0.0, 300)
    print(f"  抬 {k*20:3d} mm: 物块 z {d.xpos[obj][2]*1000:6.1f}  接触 {contacts()}"
          f"  间距 {spacing():3.0f}")

dz = (d.xpos[obj][2] - o0[2]) * 1000
print(f"\n  {'✅ 抓起' if dz > 30 else '❌ 未抓起'}  抬升 {dz:+.1f} mm")
