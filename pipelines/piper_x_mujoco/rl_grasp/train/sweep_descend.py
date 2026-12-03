# -*- coding: utf-8 -*-
"""下降深度扫描: 继续往下伸时, 指尖/垫片/物块/桌面的高度关系。

回答: 能不能靠"继续下降"让垫片够到圆柱?
"""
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
pad = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
       and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
# 手指上所有参与碰撞的 geom（含 mesh），用来算"最低点"
finger_all = [g for g in range(m.ngeom) if m.geom_bodyid[g] in (b1, b2)
              and m.geom_contype[g] != 0]
tbl = {g for g in range(m.ngeom)
       if "table" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY,
                                        m.geom_bodyid[g]) or "")}


def geom_min_z(g):
    """geom 的最低点 z（box 用角点, mesh 用顶点, 圆柱采样）"""
    R = d.geom_xmat[g].reshape(3, 3)
    c = d.geom_xpos[g]
    t = m.geom_type[g]
    if t == mujoco.mjtGeom.mjGEOM_BOX:
        h = m.geom_size[g]
        return min((c + R @ (np.array(s) * h))[2]
                   for s in itertools.product((-1, 1), repeat=3))
    if t == mujoco.mjtGeom.mjGEOM_MESH:
        mid = m.geom_dataid[g]
        adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
        return (v @ R.T + c)[:, 2].min()
    r = m.geom_size[g][0]
    return c[2] - r


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def frame():
    return 0.5*(d.xpos[b1]+d.xpos[b2]), d.xmat[l6].reshape(3, 3).copy()


def ik6(p, R, q0, iters=500, lam=0.02, w=0.5):
    q = q0.copy()
    for _ in range(iters):
        d.qpos[qadr] = q
        mujoco.mj_forward(m, d)
        mid, Rn = frame()
        ep = p-mid
        Re = R @ Rn.T
        ang = np.arccos(np.clip((np.trace(Re)-1)/2, -1, 1))
        eo = np.zeros(3) if ang < 1e-7 else ang/(2*np.sin(ang))*np.array(
            [Re[2, 1]-Re[1, 2], Re[0, 2]-Re[2, 0], Re[1, 0]-Re[0, 1]])
        if np.linalg.norm(ep) < 5e-4 and np.linalg.norm(eo) < 5e-3:
            break
        mujoco.mj_jacBody(m, d, jp, jr, l6)
        J = np.vstack([jp[:3, dadr]-skew(mid-d.xpos[l6]) @ jr[:3, dadr], w*jr[:3, dadr]])
        err = np.concatenate([ep, w*eo])
        dq = J.T @ np.linalg.solve(J @ J.T+lam**2*np.eye(6), err)
        q = np.clip(q+np.clip(dq, -0.15, 0.15), lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    return q


def R_tgt():
    z = np.array([0.0, 0.0, -1.0])
    x = np.array([0.0, 1.0, 0.0])
    x -= z*(z @ x)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


RNG = np.random.default_rng(0)
Rt = R_tgt()
print("=" * 84)
print("下降扫描 (物块 z 0.380~0.431, 桌面 0.380)")
print("=" * 84)
print(f"  {'目标z':>7}{'可达':>7}{'实际指尖z':>11}{'垫片最低z':>11}"
      f"{'手指最低z':>11}{'指-桌接触':>11}{'指-物接触':>11}")

for gz in (0.405, 0.395, 0.385, 0.375, 0.365, 0.355, 0.345, 0.335):
    mujoco.mj_resetData(m, d)
    d.qpos[oq:oq+3] = [0.45, 0.0, 0.405]
    d.qpos[oq+3:oq+7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    for _ in range(200):
        mujoco.mj_step(m, d)
    d.qpos[qadr] = ik6(np.array([0.45, 0.0, gz]), Rt, np.zeros(6))
    d.ctrl[gact] = 0.1
    for _ in range(100):
        d.ctrl[acts] = d.qpos[qadr]
        mujoco.mj_step(m, d)
    mid, _ = frame()
    pad_min = min(geom_min_z(g) for g in pad)
    finger_min = min(geom_min_z(g) for g in finger_all)
    n_tab = sum(1 for i in range(d.ncon)
                if ({d.contact[i].geom1, d.contact[i].geom2} & set(finger_all))
                and ({d.contact[i].geom1, d.contact[i].geom2} & tbl))
    n_obj = sum(1 for i in range(d.ncon)
                if ({d.contact[i].geom1, d.contact[i].geom2} & set(finger_all))
                and m.geom_bodyid[d.contact[i].geom1] == obj
                or m.geom_bodyid[d.contact[i].geom2] == obj)
    reach = "✓" if abs(mid[2]-gz) < 0.01 else f"✗(差{(mid[2]-gz)*1000:.0f})"
    print(f"  {gz*1000:7.0f}{reach:>8}{mid[2]*1000:11.1f}{pad_min*1000:11.1f}"
          f"{finger_min*1000:11.1f}{n_tab:>11}{n_obj:>11}")
