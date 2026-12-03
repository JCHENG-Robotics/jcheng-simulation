# -*- coding: utf-8 -*-
"""力矩诊断: 抓取姿态下, 重力需要多大力矩? 执行器够不够?"""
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

JN = [f"joint{i}" for i in range(1, 7)]
dadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JN])
qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JN])
acts = [m.actuator(f"act_{j}").id for j in JN]

print("=" * 70)
print("执行器参数")
print("=" * 70)
for i, j in enumerate(JN):
    a = acts[i]
    print(f"  {j}: kp={m.actuator_gainprm[a][0]:6.1f}  forcerange={np.round(m.actuator_forcerange[a],1)}"
          f"  ctrlrange={np.round(m.actuator_ctrlrange[a],2)}")

# 抓取姿态（专家轨迹里用的）
q_grasp = np.array([0.0, 2.16, -1.58, 0.57, 0.0, 0.0])
d.qpos[qadr] = q_grasp
d.ctrl[acts] = q_grasp
for _ in range(1500):
    mujoco.mj_step(m, d)

print("\n" + "=" * 70)
print("在抓取姿态下的力矩平衡")
print("=" * 70)
print(f"  {'关节':<8}{'重力力矩':>12}{'执行器出力':>12}{'指令-实际':>12}{'是否饱和':>10}")
for i, j in enumerate(JN):
    tau_grav = d.qfrc_bias[dadr[i]]
    tau_act = d.actuator_force[acts[i]]
    err = d.ctrl[acts[i]] - d.qpos[qadr[i]]
    lim = m.actuator_forcerange[acts[i]][1]
    sat = "★饱和" if abs(tau_act) > 0.98 * lim else ""
    print(f"  {j:<8}{tau_grav:12.2f}{tau_act:12.2f}{err:12.3f}{sat:>10}")

print(f"\n  关节实际: {np.round(d.qpos[qadr],3)}")
print(f"  关节指令: {np.round(q_grasp,3)}")
print(f"  偏差:     {np.round(d.qpos[qadr]-q_grasp,3)} rad"
      f" ({np.degrees(np.abs(d.qpos[qadr]-q_grasp)).max():.1f}°)")
need = np.abs(d.qfrc_bias[dadr])
print(f"\n  各关节重力力矩需求: {np.round(need,2)} N·m")
print(f"  当前 forcerange:  {np.round([m.actuator_forcerange[a][1] for a in acts],1)}")
print(f"  缺口:             {np.round(np.maximum(need - np.array([m.actuator_forcerange[a][1] for a in acts]), 0),2)}")
