# -*- coding: utf-8 -*-
"""夹爪闭环重测: 用 mj_step 驱动, 看三个关节和两指是否同步。"""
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

print("=" * 70)
print("模型里的关节 / 等式约束")
print("=" * 70)
for j in range(m.njnt):
    nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    print(f"  [{j:2d}] {nm:<18} type={m.jnt_type[j]} range=[{m.jnt_range[j][0]:.3f},"
          f" {m.jnt_range[j][1]:.3f}]")
print(f"\n  nq={m.nq} njnt={m.njnt} neq={m.neq}")
for e in range(m.neq):
    t = m.eq_type[e]
    n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.eq_obj1id[e])
    n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, m.eq_obj2id[e])
    print(f"  eq[{e}] type={t} obj1={n1} obj2={n2} polycoef={np.round(m.eq_data[e][:5],3)}")

# ---- 闭环驱动 ----
jid = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j): j for j in range(m.njnt)}
gact = m.actuator("act_gripper").id
b1, b2, bg = (m.body("gripper_link1").id, m.body("gripper_link2").id,
              m.body("gripper_link").id)

print("\n" + "=" * 70)
print("闭环驱动 (mj_step, 会求解 equality 约束)")
print("=" * 70)
print(f"  {'cmd':>6}{'q_gripper':>11}{'q_j1':>9}{'q_j2':>9}"
      f"{'指间距':>10}{'指1 位移':>11}")

mujoco.mj_resetData(m, d)
mujoco.mj_forward(m, d)
p1_0 = d.xpos[b1].copy()

for cmd in (0.0, 0.03, 0.06, 0.09, 0.0):
    d.ctrl[gact] = cmd
    for _ in range(600):
        mujoco.mj_step(m, d)
    qg = d.qpos[m.jnt_qposadr[jid["gripper"]]]
    q1 = d.qpos[m.jnt_qposadr[jid["gripper_joint1"]]]
    q2 = d.qpos[m.jnt_qposadr[jid["gripper_joint2"]]]
    gap = np.linalg.norm(d.xpos[b1] - d.xpos[b2]) * 1000
    disp = (d.xpos[b1] - p1_0) * 1000
    print(f"  {cmd*1000:5.0f}{qg*1000:10.1f}{q1*1000:9.1f}{q2*1000:9.1f}"
          f"{gap:9.1f}{disp[1]:11.1f}")
print("\n  (q 单位 mm; 指1 位移取 y 分量)")

# 力
print("\n  等式约束是否被满足: |q1 - 0.5*qg| = "
      f"{abs(d.qpos[m.jnt_qposadr[jid['gripper_joint1']]] - 0.5*d.qpos[m.jnt_qposadr[jid['gripper']]])*1000:.2f} mm")
