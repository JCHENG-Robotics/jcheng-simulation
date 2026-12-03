"""抓取实验：随机物块位姿 -> IK 到位 -> 挤压闭合 -> 抬升 100 mm。

只测"能不能夹住、会不会滑"，用来定挤压量和接触参数。
不写任何项目文件。
"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
sys.path.insert(0, P)
from expert.kinematics import Arm, TCP_Z  # noqa: E402

TABLE_Z = 0.380
R_OBJ = 0.0255
TCP_TIP = 0.1425
TIP_CLEAR = 0.005


def rot_from_closing(yaw_deg):
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    x = np.array([c, s, 0.0])
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([x, np.cross(z, x), z])


def main():
    squeeze_mm = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    kp_grip = float(sys.argv[2]) if len(sys.argv) > 2 else 200.0

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    obj = m.body("target").id
    oq = m.jnt_qposadr[m.joint("target_free").id]
    gid = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == obj)
    m.geom_size[gid][0] = R_OBJ
    r = R_OBJ
    for i in range(m.nu):
        if m.actuator_trnid[i][0] == m.joint("gripper_R").id:
            m.actuator_gainprm[i][0] = kp_grip
    act = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i): i for i in range(m.nu)}
    acts = [act[f"act_joint{k+1}_R"] for k in range(6)]
    gact = act["act_gripper_R"]

    rng = np.random.default_rng(0)
    print(f"挤压 {squeeze_mm} mm, 夹爪 kp {kp_grip}")
    print(f"{'#':>3}{'物块xy mm':>18}{'yaw':>5}{'IK':>4}{'间隙mm':>7}{'接触':>5}"
          f"{'抬升mm':>7}{'末态物块z':>9}")
    ok_n = 0
    for i in range(6):
        xy = (rng.uniform(0.86, 1.05), rng.uniform(-0.22, 0.02))
        ayaw = float(rng.uniform(0, 180))
        d.qpos[:] = 0
        d.qvel[:] = 0
        a = np.array([np.cos(np.radians(ayaw)), np.sin(np.radians(ayaw)), 0.0])
        zc = np.array([0.0, 0.0, 1.0])
        Rm = np.column_stack([a, np.cross(zc, a), zc])
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, Rm.flatten())
        d.qpos[oq:oq + 3] = [xy[0], xy[1], TABLE_Z + r]
        d.qpos[oq + 3:oq + 7] = q
        mujoco.mj_forward(m, d)
        z0 = float(d.xpos[obj][2])

        arm = Arm(m, d, "R")
        # 抓取位姿：闭合轴垂直于圆柱轴；指尖必须离桌
        closing_yaw = np.degrees(np.arctan2(-np.sin(np.radians(ayaw)), np.cos(np.radians(ayaw))))
        R_g = rot_from_closing(closing_yaw + 90.0)
        p_obj = np.array([xy[0], xy[1], TABLE_Z + r])
        tip_off = TCP_TIP - TCP_Z
        p_g = p_obj + np.array([0, 0, tip_off - TIP_CLEAR * 0])   # 先按物块中心
        p_g[2] = max(p_g[2], TABLE_Z + tip_off + TIP_CLEAR)
        p_pre = p_g + np.array([0, 0, 0.05])

        q_home = arm.lo + 0.5 * (arm.hi - arm.lo)
        arm.set_q(q_home)
        d.qvel[:] = 0
        for a_ in acts:
            d.ctrl[a_] = 0
        d.ctrl[gact] = 0.09
        for _ in range(100):
            mujoco.mj_step(m, d)

        ok1, e1, _ = arm.ik(p_pre, R_g, iters=200)
        q1 = arm.q().copy()
        arm.set_q(q_home)
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)

        def drive(qf, qt, n, grip, settle=700):
            for k in range(n):
                t = (k + 1) / n
                qq = qf + t * (qt - qf)
                for j, a_ in enumerate(acts):
                    d.ctrl[a_] = qq[j]
                d.ctrl[gact] = grip
                mujoco.mj_step(m, d)
            for _ in range(settle):
                for j, a_ in enumerate(acts):
                    d.ctrl[a_] = qt[j]
                d.ctrl[gact] = grip
                mujoco.mj_step(m, d)

        drive(q_home, q1, 500, 0.09, settle=400)
        ok2, e2, _ = arm.ik(p_g, R_g, iters=200)
        q2 = arm.q().copy()
        arm.set_q(q1)
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        drive(q1, q2, 400, 0.09, settle=400)

        # 闭合：指令 = 直径 - 挤压量
        cmd = max(0.0, 2 * r - squeeze_mm * 1e-3)
        for _ in range(400):
            for j, a_ in enumerate(acts):
                d.ctrl[a_] = arm.q()[j]
            d.ctrl[gact] = cmd
            mujoco.mj_step(m, d)
        gap = float(d.qpos[m.jnt_qposadr[m.joint("gripper_R").id]])
        pads = {g for g in range(m.ngeom)
                if m.geom_bodyid[g] in (m.body("gripper_link1_R").id, m.body("gripper_link2_R").id)
                and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX}
        touch = sum(1 for c in d.contact
                    if (c.geom1 in pads and c.geom2 == gid) or (c.geom2 in pads and c.geom1 == gid))

        # 抬升 100 mm
        arm.ik(p_g + np.array([0, 0, 0.10]), R_g, iters=200)
        q3 = arm.q().copy()
        arm.set_q(q2)
        d.qvel[:] = 0
        mujoco.mj_forward(m, d)
        drive(q2, q3, 400, cmd, settle=400)
        lift = float(d.xpos[obj][2]) - z0
        good = lift > 0.05
        ok_n += good
        print(f"{i:>3}{str(np.round(np.array(xy)*1000,0)):>18}{ayaw:>5.0f}"
              f"{'✅' if ok2 else '❌':>4}{gap*1000:>7.1f}{touch:>5}{lift*1000:>7.0f}"
              f"{float(d.xpos[obj][2])*1000:>9.0f}{'  ✅' if good else '  ❌'}")
    print(f"成功 {ok_n}/6")


if __name__ == "__main__":
    main()
