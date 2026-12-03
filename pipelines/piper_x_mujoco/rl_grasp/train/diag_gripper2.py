# -*- coding: utf-8 -*-
"""夹爪传动检查: gripper 关节挂在哪, 开合时哪些 body 在动。"""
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
jid = m.joint("gripper").id
gadr = m.jnt_qposadr[jid]

print("=" * 68)
print("夹爪传动检查")
print("=" * 68)
print(f"  gripper 关节: type={m.jnt_type[jid]}  range={m.jnt_range[jid]}"
      f"  qposadr={gadr}")
print(f"  关节所属 body: {m.body(m.jnt_bodyid[jid]).id} "
      f"= {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.jnt_bodyid[jid])}")

print("\n  夹爪子树所有 body:")
sub = []
for b in range(m.nbody):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or f"body{b}"
    if any(k in name for k in ("gripper", "link6", "link5")):
        sub.append((b, name))
        print(f"    [{b:2d}] {name:<20} parent={m.body_parentid[b]:<2d}"
              f" pos={np.round(m.body_pos[b],3)}")

pos0 = {}
d.qpos[gadr] = 0.0
mujoco.mj_forward(m, d)
for b, _ in sub:
    pos0[b] = d.xpos[b].copy()

print("\n  开度 0 -> 90 mm 时各 body 的位移:")
d.qpos[gadr] = 0.09
mujoco.mj_forward(m, d)
for b, name in sub:
    dpos = (d.xpos[b] - pos0[b]) * 1000
    print(f"    {name:<20} 位移 ({dpos[0]:+7.1f}, {dpos[1]:+7.1f}, {dpos[2]:+7.1f}) mm")

# 关节轴
print(f"\n  关节轴(世界): {np.round(d.xaxis[m.jnt_dofadr[jid]],3)}")
print(f"  关节锚点(世界): {np.round(d.xanchor[m.jnt_dofadr[jid]],3)}")
