# -*- coding: utf-8 -*-
"""夹爪几何检查: 手指在哪、能张多开、能不能夹住 Ø50 圆柱。"""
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
gadr = m.jnt_qposadr[m.joint("gripper").id]

print("=" * 66)
print("夹爪几何")
print("=" * 66)
for b in ("gripper_base", "gripper_link1", "gripper_link2"):
    try:
        bid = m.body(b).id
    except Exception:
        continue
    gs = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid]
    print(f"\n  {b}: {len(gs)} 个 geom")
    for g in gs:
        t = m.geom_type[g]
        nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "-"
        print(f"    {nm:<22} type={t} size={np.round(m.geom_size[g],4)}"
              f" pos={np.round(m.geom_pos[g],3)}")

for gap in (0.0, 0.05, 0.09, 0.10):
    d.qpos[gadr] = gap
    mujoco.mj_forward(m, d)
    p1 = d.xpos[m.body("gripper_link1").id]
    p2 = d.xpos[m.body("gripper_link2").id]
    print(f"\n  开度 {gap*1000:5.1f} mm -> 两指间距 {np.linalg.norm(p1-p2)*1000:5.1f} mm"
          f"   中点 {np.round(0.5*(p1+p2),3)}")

# 圆柱尺寸
bid = m.body("target").id
g = [i for i in range(m.ngeom) if m.geom_bodyid[i] == bid][0]
print(f"\n  物块: type={m.geom_type[g]} size={np.round(m.geom_size[g],4)}"
      f" -> 直径 {m.geom_size[g][0]*2000:.0f} mm")
print(f"  夹爪最大开度: {m.jnt_range[m.joint('gripper').id][1]*1000:.0f} mm")
