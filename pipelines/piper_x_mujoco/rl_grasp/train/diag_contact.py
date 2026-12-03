# -*- coding: utf-8 -*-
"""接触几何检查: 闭合时手指垫片到底在哪, 和物块有没有真正重叠。"""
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
acts = [m.actuator(f"act_{j}").id for j in JN]
gact = m.actuator("act_gripper").id
b1, b2 = m.body("gripper_link1").id, m.body("gripper_link2").id
obj = m.body("target").id

print("=" * 68)
print("手指垫片 geom 属性")
print("=" * 68)
pad_geoms = []
for g in range(m.ngeom):
    if m.geom_bodyid[g] in (b1, b2):
        pad_geoms.append(g)
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"
        mid = m.geom_dataid[g]
        print(f"  {nm}: type={m.geom_type[g]} (7=mesh) dataid={mid}"
              f" size={np.round(m.geom_size[g],4)}")
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and mid >= 0:
            print(f"        mesh: nvert={m.mesh_vertnum[mid]} nface={m.mesh_facenum[mid]}")

og = [g for g in range(m.ngeom) if m.geom_bodyid[g] == obj][0]
print(f"\n  物块 geom: type={m.geom_type[og]} (5=cylinder) size={np.round(m.geom_size[og],4)}")

# 检查接触对是否被排除
print(f"\n  contact exclude 对: {m.nexclude}")
for e in range(m.nexclude):
    n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.exclude_signature[e] >> 16)
    n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.exclude_signature[e] & 0xFFFF)
    print(f"    {n1} <-> {n2}")

# 把物块放到 x=0.45，手动摆一个"手指夹住物块"的姿态，检查接触
oq = m.jnt_qposadr[m.joint("target_free").id]
d.qpos[oq:oq + 3] = [0.45, 0.0, 0.405]
d.qpos[oq + 3:oq + 7] = [1, 0, 0, 0]
mujoco.mj_forward(m, d)

# 尝试若干关节配置，找指尖中点在物块中心附近且工具轴朝下的
RNG = np.random.default_rng(1)
l6 = m.body("link6").id
best = None
for _ in range(6000):
    q = RNG.uniform(lo, hi)
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    mid = 0.5 * (d.xpos[b1] + d.xpos[b2])
    tool = d.xmat[l6].reshape(3, 3)[:, 2]
    sc = np.linalg.norm(mid - np.array([0.45, 0, 0.43])) + 0.05 * np.arccos(np.clip(tool[2] * -1, -1, 1))
    if best is None or sc < best[0]:
        best = (sc, q.copy())
q = best[1]
d.qpos[qadr] = q
d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = 0.06
mujoco.mj_forward(m, d)
print(f"\n  试摆姿态: 指尖中点 {np.round(0.5*(d.xpos[b1]+d.xpos[b2]),3)}")
for g in pad_geoms:
    print(f"    垫片世界位置 {np.round(d.geom_xpos[g],4)}")
print(f"    物块位置 {np.round(d.xpos[obj],4)}")
print(f"    当前接触数 {d.ncon}")
