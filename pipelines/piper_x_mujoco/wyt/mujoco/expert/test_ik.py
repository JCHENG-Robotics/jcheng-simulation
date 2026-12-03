"""IK 精度测试：从初始姿态出发，让右臂 TCP 到达若干目标位姿。"""
import os
import sys

import mujoco
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/wyt/piper_kit/mujoco")
sys.path.insert(0, P)
from expert.kinematics import Arm  # noqa: E402

m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
d = mujoco.MjData(m)
d.qpos[:] = 0
mujoco.mj_forward(m, d)

arm = Arm(m, d, "R")
p0, R0 = arm.tcp()
print(f"初始 TCP: {np.round(p0*1000,1)} mm")

# 目标：桌面上的若干点，夹爪朝下（接近方向 -z，闭合方向 y）
def downward(yaw_deg=0.0):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    # 列: x=闭合方向, y=手指方向, z=接近方向(向下 -> -z)
    x = np.array([c, s, 0.0])
    y = np.array([-s, c, 0.0])
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([x, y, z])


print(f"\n{'目标 (mm)':>28}{'yaw':>6}{'成功':>6}{'位置误差mm':>12}{'姿态误差°':>11}")
ok_n = 0
for tgt in [(0.95, -0.10, 0.45), (0.85, 0.05, 0.42), (1.05, -0.15, 0.50),
            (0.90, -0.20, 0.40), (1.00, 0.10, 0.46)]:
    for yaw in (0, 45):
        arm.set_q(arm.lo + 0.5 * (arm.hi - arm.lo))
        ok, ep, er = arm.ik(np.array(tgt), downward(yaw))
        ok_n += bool(ok)
        print(f"{str(np.round(np.array(tgt)*1000,0)):>28}{yaw:>6}"
              f"{'✅' if ok else '❌':>6}{ep*1000:>12.1f}{np.degrees(er):>11.1f}")

print(f"\n成功率 {ok_n}/10")
