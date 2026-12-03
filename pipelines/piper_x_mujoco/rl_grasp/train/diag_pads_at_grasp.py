# -*- coding: utf-8 -*-
"""在抓取姿态下，精确对比垫片与物块的世界包围盒。"""
import itertools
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

pad_g = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
         and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
obj_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == obj]


def box_world(g):
    c = d.geom_xpos[g]
    R = d.geom_xmat[g].reshape(3, 3)
    h = m.geom_size[g]
    pts = [c + R @ np.array([sx*h[0], sy*h[1], sz*h[2]])
           for sx, sy, sz in itertools.product((-1, 1), repeat=3)]
    return np.array(pts)


def pads_bounds(bid):
    gs = [g for g in pad_g if m.geom_bodyid[g] == bid]
    p = np.concatenate([box_world(g) for g in gs])
    return p.min(0), p.max(0)


def obj_bounds():
    c = d.xpos[obj]
    h = m.geom_size[obj_geoms[0]]
    R = d.xmat[obj].reshape(3, 3)
    pts = [c + R @ np.array([sx*h[0], sy*h[0], sz*h[1]])
           for sx, sy, sz in itertools.product((-1, 1), repeat=3)]
    p = np.array(pts)
    return p.min(0), p.max(0)


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5 * (d.xpos[b1] + d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0.0])
    x -= z * (z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def ik6(p, R, q0, iters=400, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        ep = p - mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2,1]-Re[1,2], Re[0,2]-Re[2,0], Re[1,0]-Re[0,1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr] - skew(mid - d.xpos[l6]) @ jr[:3, dadr],
                       w * jr[:3, dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2*np.eye(6), err)
        q = np.clip(q + np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


RNG = np.random.default_rng(0)


def ik_multi(p, R, qh):
    best = None
    for q0 in [qh, np.zeros(6)] + [RNG.uniform(lo*0.7, hi*0.7) for _ in range(5)]:
        q = ik6(p, R, q0)
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, _ = frame()
        dp = np.linalg.norm(p - mid)
        if best is None or dp < best[0]:
            best = (dp, q)
    return best[1], best[0]


mujoco.mj_resetData(m, d)
d.qpos[oq:oq+3] = [0.45, 0.0, 0.405]
d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)
for _ in range(200):
    mujoco.mj_step(m, d)
ob0, ob1 = obj_bounds()
print(f"物块包围盒: x[{ob0[0]:.3f},{ob1[0]:.3f}] y[{ob0[1]:+.3f},{ob1[1]:+.3f}]"
      f" z[{ob0[2]:.3f},{ob1[2]:.3f}]")

Rt = R_tgt()
for gz in (0.36, 0.405, 0.45):
    q, err = ik_multi(np.array([0.45, 0.0, gz]), Rt, np.zeros(6))
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid, R = frame()
    print(f"\n目标 z={gz*1000:.0f} mm  (IK 残差 {err*1000:.1f} mm, 指尖中点 {np.round(mid,3)})")
    for bid, tag in ((b1, "指1"), (b2, "指2")):
        lo_, hi_ = pads_bounds(bid)
        print(f"  {tag} 垫片: x[{lo_[0]:.3f},{hi_[0]:.3f}] y[{lo_[1]:+.3f},{hi_[1]:+.3f}]"
              f" z[{lo_[2]:.3f},{hi_[2]:.3f}]")
    lo1, hi1 = pads_bounds(b1)
    lo2, hi2 = pads_bounds(b2)
    print(f"  两片在 y 的间隙: {lo2[1]-hi1[1]:+.4f} m")
    print(f"  垫片 z 与物块 z 的重叠: "
          f"{min(hi1[2], ob1[2]) - max(lo1[2], ob0[2]):+.4f} m")
