# -*- coding: utf-8 -*-
"""对比: 垫片的视觉网格包围盒 vs MuJoCo 用于碰撞的 AABB。"""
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

print("=" * 70)
print("垫片: 视觉网格 vs 碰撞 AABB")
print("=" * 70)
for g in range(m.ngeom):
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
    if bn not in ("gripper_link1", "gripper_link2"):
        continue
    mid = m.geom_dataid[g]
    adr, num = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    v = m.mesh_vert[adr:adr + num].reshape(-1, 3)
    Rs = np.zeros(9)
    mujoco.mju_quat2Mat(Rs, m.geom_quat[g])
    vb = v @ Rs.reshape(3, 3).T + m.geom_pos[g]
    lo, hi = vb.min(0), vb.max(0)

    aabb_c, aabb_h = m.geom_aabb[g][:3], m.geom_aabb[g][3:]
    print(f"\n  {bn}  (mesh {num} 顶点)")
    print(f"    视觉网格 bbox: 中心 {np.round((lo+hi)/2,4)}  半尺寸 {np.round((hi-lo)/2,4)}")
    print(f"    碰撞 AABB    : 中心 {np.round(aabb_c,4)}  半尺寸 {np.round(aabb_h,4)}")
    print(f"    geom_pos     : {np.round(m.geom_pos[g],4)}")
    print(f"    geom_quat    : {np.round(m.geom_quat[g],4)}")
    print(f"    contype={m.geom_contype[g]} conaffinity={m.geom_conaffinity[g]}"
          f" condim={m.geom_condim[g]} margin={m.geom_margin[g]}")
    print(f"    friction={np.round(m.geom_friction[g],3)}")

# 物块
og = [g for g in range(m.ngeom) if m.geom_bodyid[g] == m.body("target").id][0]
print(f"\n  物块: aabb 中心 {np.round(m.geom_aabb[og][:3],4)}"
      f" 半尺寸 {np.round(m.geom_aabb[og][3:],4)}  condim={m.geom_condim[og]}")

# 张开时两指 AABB 之间的净空
d.qpos[m.jnt_qposadr[m.joint("gripper").id]] = 0.09
mujoco.mj_forward(m, d)
print("\n  张开 90mm 时两指的 AABB (世界系, 只列 y):")
for g in range(m.ngeom):
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]) or ""
    if bn in ("gripper_link1", "gripper_link2"):
        c = d.geom_xpos[g]
        h = m.geom_aabb[g][3:]
        print(f"    {bn}: y ∈ [{c[1]-h[1]:.4f}, {c[1]+h[1]:.4f}]  (中心 {c[1]:.4f})")
