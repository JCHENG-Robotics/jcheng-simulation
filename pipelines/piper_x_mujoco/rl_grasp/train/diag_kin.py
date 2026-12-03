# -*- coding: utf-8 -*-
"""运动学探针：搞清楚每个关节往哪个方向动。"""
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
lo = np.array([m.jnt_range[m.joint(j).id][0] for j in JN])
hi = np.array([m.jnt_range[m.joint(j).id][1] for j in JN])
l6, f1, f2 = m.body("link6").id, m.body("gripper_link1").id, m.body("gripper_link2").id


def probe(q):
    d.qpos[qadr] = q
    mujoco.mj_forward(m, d)
    ee = 0.5 * (d.xpos[f1] + d.xpos[f2])
    R = d.xmat[l6].reshape(3, 3)
    return ee, R


print("=" * 70)
print("运动学探针")
print("=" * 70)
print(f"  关节范围:")
for i, j in enumerate(JN):
    print(f"    {j}: [{np.degrees(lo[i]):7.1f}°, {np.degrees(hi[i]):7.1f}°]")

ee0, R0 = probe(np.zeros(6))
print(f"\n  q=0: 指尖 {np.round(ee0,3)}")
print(f"       link6 的 x 轴 {np.round(R0[:,0],2)}  y {np.round(R0[:,1],2)}  z {np.round(R0[:,2],2)}")
print(f"       (-z) = {np.round(-R0[:,2],2)}   (+z) = {np.round(R0[:,2],2)}")

print(f"\n  单关节扰动测试 (看指尖往哪边走):")
for i in range(6):
    for dv in (0.5, -0.5):
        q = np.zeros(6)
        q[i] = dv
        if not (lo[i] - 1e-6 <= dv <= hi[i] + 1e-6):
            print(f"    j{i+1} {dv:+.1f}: 超出限位")
            continue
        ee, R = probe(q)
        dd = ee - ee0
        print(f"    j{i+1} {dv:+.1f}: 指尖位移 ({dd[0]*1000:+7.1f}, {dd[1]*1000:+7.1f}, {dd[2]*1000:+7.1f}) mm"
              f"   工具轴(-z) {np.round(-R[:,2],2)}")

# 手的几何尺度
ee_bent, _ = probe(np.array([0, 0, -1.0, 0, 0, 0]))
print(f"\n  j3=-1.0: 指尖 {np.round(ee_bent,3)}  (z 变化 {(ee_bent[2]-ee0[2])*1000:+.1f} mm)")
ee_b2, _ = probe(np.array([0, 1.0, 0, 0, 0, 0]))
print(f"  j2=+1.0: 指尖 {np.round(ee_b2,3)}  (z 变化 {(ee_b2[2]-ee0[2])*1000:+.1f} mm)")
