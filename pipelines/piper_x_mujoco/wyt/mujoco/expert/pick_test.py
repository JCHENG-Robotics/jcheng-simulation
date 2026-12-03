"""抓取位姿生成 + 单臂抓取测试。

物体：圆柱（Ø60）平躺，长轴水平。
抓取：从上方抓，夹爪闭合方向垂直于物体长轴。
"""
import os
import sys

import mujoco
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/wyt/piper_kit/mujoco")
sys.path.insert(0, P)
from expert.kinematics import Arm  # noqa: E402

TABLE_Z = 0.380
R_OBJ = 0.030


def rot_from_closing(closing_yaw_deg: float) -> np.ndarray:
    """构造 TCP 姿态：z = 接近方向(向下)，x = 闭合方向。"""
    c, s = np.cos(np.radians(closing_yaw_deg)), np.sin(np.radians(closing_yaw_deg))
    x = np.array([c, s, 0.0])          # 闭合方向（水平）
    z = np.array([0.0, 0.0, -1.0])     # 接近方向（向下）
    y = np.cross(z, x)                 # 手指方向
    return np.column_stack([x, y, z])


def grasp_pose(obj_xy, obj_axis_yaw_deg: float, dwell=0.0):
    """返回 (TCP 位置, 旋转矩阵)。闭合方向垂直于物体长轴。"""
    a = np.array([np.cos(np.radians(obj_axis_yaw_deg)),
                  np.sin(np.radians(obj_axis_yaw_deg)), 0.0])
    closing = np.array([-a[1], a[0], 0.0])       # 垂直于长轴
    yaw = np.degrees(np.arctan2(closing[1], closing[0]))
    p = np.array([obj_xy[0], obj_xy[1], TABLE_Z + R_OBJ + dwell])
    return p, rot_from_closing(yaw)


def main():
    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    obj = m.body("target").id
    qadr = m.jnt_qposadr[m.joint("target_free").id]
    gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == obj][0]
    m.geom_size[gid][0] = R_OBJ
    m.geom_quat[gid] = [1, 0, 0, 0]
    act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}

    arm = Arm(m, d, "R")
    rng = np.random.default_rng(0)
    ok_n = 0
    print(f"{'#':>3}{'物块(mm)':>22}{'yaw':>6}{'IK':>5}{'抬升mm':>9}{'判定':>6}")
    for i in range(10):
        xy = (rng.uniform(0.86, 1.05), rng.uniform(-0.22, 0.02))
        ayaw = float(rng.uniform(0, 180))
        # 放物体
        d.qpos[:] = 0
        a = np.array([np.cos(np.radians(ayaw)), np.sin(np.radians(ayaw)), 0.0])
        t1 = np.array([a[1], -a[0], 0.0])
        Rmat = np.column_stack([t1, np.cross(a, t1), a])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, Rmat.flatten())
        d.qpos[qadr:qadr+3] = [xy[0], xy[1], TABLE_Z + R_OBJ]
        d.qpos[qadr+3:qadr+7] = q
        mujoco.mj_forward(m, d)
        z0 = float(d.xpos[obj][2])

        arm.set_q(arm.lo + 0.5 * (arm.hi - arm.lo))
        p_g, R_g = grasp_pose(xy, ayaw, dwell=0.0)
        p_pre = p_g + np.array([0, 0, 0.08])

        ok1, e1, _ = arm.ik(p_pre, R_g)
        ok2, e2, _ = arm.ik(p_g, R_g)
        ik_ok = ok1 and ok2

        # 闭合 + 抬升
        d.ctrl[:] = 0
        d.ctrl[act["act_gripper_R"]] = 0.0
        for _ in range(150):
            mujoco.mj_step(m, d)
        p_up = p_g + np.array([0, 0, 0.10])
        arm.ik(p_up, R_g, iters=80)
        for _ in range(200):
            mujoco.mj_step(m, d)
        lift = float(d.xpos[obj][2]) - z0
        good = ik_ok and lift > 0.05
        ok_n += good
        print(f"{i:>3}{str(np.round(np.array(xy)*1000,0)):>22}{ayaw:>6.0f}"
              f"{'✅' if ik_ok else '❌':>5}{lift*1000:>9.0f}"
              f"{'✅' if good else '❌':>6}")
    print(f"\n成功率 {ok_n}/10")


if __name__ == "__main__":
    main()
