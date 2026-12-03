# -*- coding: utf-8 -*-
"""验证重力补偿是否生效: 同一姿态, 开/关补偿对比稳态关节误差。"""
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
acts = [m.actuator(f"act_{j}").id for j in JN]

q_cmd = np.array([0.0, 1.96, -1.37, 1.07, 0.0, -2.88])

for comp in (False, True):
    mujoco.mj_resetData(m, d)
    d.qpos[qadr] = q_cmd
    mujoco.mj_forward(m, d)
    d.ctrl[acts] = q_cmd
    for k in range(3000):
        if comp:
            d.qfrc_applied[:] = 0.0
            d.qfrc_applied[dadr] = d.qfrc_bias[dadr]
        mujoco.mj_step(m, d)
    err = d.qpos[qadr] - q_cmd
    tau_need = d.qfrc_bias[dadr].copy()
    print(f"\n重力补偿 {'开' if comp else '关'}:")
    print(f"  关节误差 {np.round(err,3)}  (最大 {np.degrees(np.abs(err)).max():.1f}°)")
    print(f"  重力力矩 {np.round(tau_need,2)}")
    print(f"  执行器力 {np.round([d.actuator_force[a] for a in acts],2)}")
    print(f"  qfrc_applied(臂) {np.round(d.qfrc_applied[dadr],2)}")

# 检查 qfrc_applied 是否在 mj_step 后被清零
mujoco.mj_resetData(m, d)
d.qfrc_applied[dadr[1]] = 5.0
print(f"\nmj_step 前 qfrc_applied[j2] = {d.qfrc_applied[dadr[1]]:.2f}")
mujoco.mj_step(m, d)
print(f"mj_step 后 qfrc_applied[j2] = {d.qfrc_applied[dadr[1]]:.2f}"
      f"   {'← 被清零!' if abs(d.qfrc_applied[dadr[1]]) < 1e-9 else '保留'}")
