# -*- coding: utf-8 -*-
"""检查接触开关: 为什么几何重叠却不产生接触。"""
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

print("=" * 78)
print("物块 geom 属性")
print("=" * 78)
for g in range(m.ngeom):
    if m.geom_bodyid[g] == m.body("target").id:
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"
        print(f"  {nm}: type={m.geom_type[g]} size={np.round(m.geom_size[g],4)}")
        print(f"    contype={m.geom_contype[g]} conaffinity={m.geom_conaffinity[g]}"
              f" condim={m.geom_condim[g]}")
        print(f"    group={m.geom_group[g]} margin={m.geom_margin[g]}"
              f" gap={m.geom_gap[g]}")
        print(f"    friction={np.round(m.geom_friction[g],4)}"
              f" solref={np.round(m.geom_solref[g],4)}")

print()
print("=" * 78)
print("手指垫片 geom 属性 (前 4 个)")
print("=" * 78)
b1 = m.body("gripper_link1").id
cnt = 0
for g in range(m.ngeom):
    if m.geom_bodyid[g] == b1 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX:
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or f"geom{g}"
        print(f"  {nm}: contype={m.geom_contype[g]} conaffinity={m.geom_conaffinity[g]}"
              f" condim={m.geom_condim[g]} group={m.geom_group[g]}")
        print(f"    priority={m.geom_priority[g]} solref={np.round(m.geom_solref[g],4)}"
              f" friction={np.round(m.geom_friction[g],4)}")
        cnt += 1
        if cnt >= 3:
            break

print()
print("=" * 78)
print("exclude 对 (检查是否误排除了手指-物块)")
print("=" * 78)
for e in range(m.nexclude):
    sig = m.exclude_signature[e]
    b_a = (sig >> 16) & 0xFFFF
    b_b = sig & 0xFFFF
    na = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b_a)
    nb = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b_b)
    print(f"  {na} <-> {nb}")

print()
print("=" * 78)
print("全局接触设置")
print("=" * 78)
print(f"  m.opt.collision = {m.opt.collision}  (0 = 全部关闭)")
print(f"  m.opt.disableflags = {m.opt.disableflags}")
print(f"  m.nconmax = {m.nconmax}  m.njmax = {m.njmax}")
print(f"  m.opt.cone = {m.opt.cone}  impratio={m.opt.impratio}")
