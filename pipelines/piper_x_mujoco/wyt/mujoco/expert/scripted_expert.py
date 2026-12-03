"""脚本专家：随机物块位姿 -> 抓取 -> 抬升 -> 空中交接 -> 固定位置放置。

与真机端对齐的约定
------------------
* 数据集 L 臂 = 仿真 _R 臂（给手），数据集 R 臂 = 仿真无后缀臂（受手）
* 物块在 x∈[0.86,1.05]、y∈[-0.22,0.02] 内随机，轴向 yaw 0~180°
* 抓取：从上方抓，闭合轴严格 ⟂ 物块长轴；TCP 取垫片质心
* **接近方向带 10~30° 倾角**（朝各自底座）：手腕 joint5 限位 ±89°，
  垂直向下正好卡限位，真机数据本身也带 ~11° 倾角
* 夹爪：闭合指令 = 直径 − 4 mm，靠接触产生夹持力（不回放测量开度）
* 交接：两手沿物块长轴各夹一头（TCP 相距 90 mm），受手先闭合，确认后给手再松

用法:
    python -m expert.scripted_expert          # 随机一集
    python -m expert.scripted_expert 3        # 固定种子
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
HALF_LEN = 0.075
SQUEEZE = 0.004
TIP_CLEAR = 0.005
TIP_OFF = 0.1425 - TCP_Z
HANDOVER = np.array([0.68, -0.05, 0.62])
PLACE = np.array([0.32, -0.10])
TILTS = (10, 15, 20, 25, 30)
DOWN = np.array([0.0, 0.0, -1.0])


def pose_from(axis, tilt_deg, toward):
    """夹爪姿态：x=闭合, y=轴, z=接近(朝下，向 toward 方向倾斜)。"""
    t = np.array(toward, float)
    t[2] = 0.0
    if np.linalg.norm(t) < 1e-6:
        t = np.array([1.0, 0.0, 0.0])
    t /= np.linalg.norm(t)
    z = np.cos(np.radians(tilt_deg)) * DOWN + np.sin(np.radians(tilt_deg)) * t
    z /= np.linalg.norm(z)
    c = np.cross(axis, z)
    c /= np.linalg.norm(c)
    y = np.cross(z, c)
    return np.column_stack([c, y, z])


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    rng = np.random.default_rng(seed)

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    obj = m.body("target").id
    oq = m.jnt_qposadr[m.joint("target_free").id]
    gid = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == obj)
    m.geom_size[gid][0] = R_OBJ
    m.geom_size[gid][1] = HALF_LEN

    armG = Arm(m, d, "R")
    armR = Arm(m, d, "")
    baseG = np.array(m.body("base_link_R").id and d.xpos[m.body("base_link_R").id])
    baseR = np.array(d.xpos[m.body("base_link").id])

    # ---------- 录像 ----------
    import cv2
    os.makedirs(os.path.join(P, "renders"), exist_ok=True)
    OUT = os.path.join(P, "renders", f"expert_ep{seed}.mp4")
    ren = mujoco.Renderer(m, 480, 640)
    writer = cv2.VideoWriter(OUT, cv2.VideoWriter_fourcc(*"mp4v"), 20, (640 * 3, 480))
    cams = ["main_cam", "wrist_cam", "wrist_cam_R"]
    REC = {"n": 0}

    def step():
        mujoco.mj_step(m, d)
        REC["n"] += 1
        if REC["n"] % 50 == 0:
            panels = []
            for cam in cams:
                ren.update_scene(d, camera=m.camera(cam).id)
                img = ren.render().copy()
                cv2.putText(img, f"{cam}  {REC['n']/1000.0:5.2f}s", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1, cv2.LINE_AA)
                panels.append(img)
            writer.write(np.hstack(panels))

    def acts(arm):
        suf = arm.suffix
        return ([m.actuator(f"act_joint{i}{suf}").id for i in range(1, 7)],
                m.actuator(f"act_gripper{suf}").id)

    def drive(arm, q_from, q_to, n, grip, settle=500):
        act, ag = acts(arm)
        for k in range(n):
            t = (k + 1) / n
            q = q_from + t * (q_to - q_from)
            for j, a in enumerate(act):
                d.ctrl[a] = q[j]
            d.ctrl[ag] = grip
            step()
        for _ in range(settle):
            for j, a in enumerate(act):
                d.ctrl[a] = q_to[j]
            d.ctrl[ag] = grip
            step()

    def solve(arm, p, R, iters=220, n_start=6):
        q0 = arm.q()
        rng2 = np.random.default_rng(7)
        cands = [q0, arm.lo + 0.5 * (arm.hi - arm.lo), np.zeros(6)]
        for _ in range(n_start):
            cands.append(arm.lo + rng2.random(6) * (arm.hi - arm.lo))
        best = None
        for qc in cands:
            arm.set_q(np.clip(qc, arm.lo, arm.hi))
            arm.ik(p, R, iters=iters)
            pc, Rc = arm.tcp()
            ep = float(np.linalg.norm(pc - p))
            er = float(np.linalg.norm(Arm.rot_err(Rc, R)))
            score = ep + 0.05 * er
            if best is None or score < best[0]:
                best = (score, arm.q().copy(), ep, er)
        arm.set_q(q0)
        return best[1], best[2], best[3]

    def best_pose(arm, p, axis, toward):
        """在若干倾角里挑 IK 残差最小的一组姿态。"""
        best = None
        for tilt in TILTS:
            R = pose_from(axis, tilt, toward)
            q, ep, er = solve(arm, p, R)
            if best is None or ep + 0.05 * er < best[3]:
                best = (R, q, ep, ep + 0.05 * er, tilt)
        return best

    # ---------- 物块 ----------
    xy = np.array([rng.uniform(0.86, 1.05), rng.uniform(-0.22, 0.02)])
    yaw = float(rng.uniform(0, 180))
    axis = np.array([np.cos(np.radians(yaw)), np.sin(np.radians(yaw)), 0.0])
    p_obj = np.array([xy[0], xy[1], TABLE_Z + R_OBJ])
    R_obj = np.column_stack([axis, np.cross([0, 0, 1.0], axis), [0, 0, 1.0]])
    q0 = np.zeros(4)
    mujoco.mju_mat2Quat(q0, R_obj.flatten())
    d.qpos[oq:oq + 3] = p_obj
    d.qpos[oq + 3:oq + 7] = q0
    mujoco.mj_forward(m, d)
    print(f"物块 xy {np.round(xy*1000,0)} mm, yaw {yaw:.0f}°")

    # ---------- 给手抓取（抓一角，留半截给受手） ----------
    p_tcp_g = p_obj + axis * (-0.045)
    p_tcp_g[2] = max(p_obj[2], TABLE_Z + TIP_OFF + TIP_CLEAR)
    R_g, q_pre, ep_pre, score, tilt_g = best_pose(armG, p_tcp_g + np.array([0, 0, 0.06]),
                                                  axis, baseG - p_tcp_g)
    R_g = pose_from(axis, tilt_g, baseG - p_tcp_g)
    q_gr, ep_gr, er_gr = solve(armG, p_tcp_g, R_g)
    print(f"给手: 倾角 {tilt_g}°  预抓 {ep_pre*1000:.1f}mm  抓取 {ep_gr*1000:.1f}mm "
          f"姿态 {np.degrees(er_gr):.1f}°")

    q_home_G = armG.lo + 0.5 * (armG.hi - armG.lo)
    armG.set_q(q_home_G)
    d.qvel[:] = 0
    actG, agG = acts(armG)
    for a in actG:
        d.ctrl[a] = 0
    d.ctrl[agG] = 0.09
    for _ in range(120):
        step()

    drive(armG, q_home_G, q_pre, 600, 0.09, 500)
    drive(armG, q_pre, q_gr, 400, 0.09, 500)
    g_cmd = max(0.0, 2 * R_OBJ - SQUEEZE)
    for _ in range(400):
        for j, a in enumerate(actG):
            d.ctrl[a] = d.qpos[armG.qadr[j]]
        d.ctrl[agG] = g_cmd
        step()
    gap = float(d.qpos[m.jnt_qposadr[m.joint("gripper_R").id]])
    pads = {g for g in range(m.ngeom)
            if m.geom_bodyid[g] in (armG.b1, armG.b2)
            and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX}
    touch = sum(1 for c in d.contact
                if (c.geom1 in pads and c.geom2 == gid) or (c.geom2 in pads and c.geom1 == gid))
    print(f"  闭合间隙 {gap*1000:.1f} mm, 垫片接触 {touch}, 物块 z {d.xpos[obj][2]*1000:.0f}")

    # 抬升
    q_lift, ep_l, er_l = solve(armG, p_tcp_g + np.array([0, 0, 0.12]), R_g)
    drive(armG, q_gr, q_lift, 400, g_cmd, 500)
    z_lift = float(d.xpos[obj][2])
    print(f"  抬升后物块 z {z_lift*1000:.0f} mm (原来 {p_obj[2]*1000:.0f})")

    # ---------- 移到交接点 ----------
    # 交接：物块竖直，一高一低。给手夹下端，工具水平朝 -x（从自己往物块）
    H = HANDOVER.copy()
    p_give_h = H + np.array([0.0, 0.0, -0.045])
    p_recv_h = H + np.array([0.0, 0.0, +0.045])
    R_give_h = np.column_stack([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])
    R_recv_h = np.column_stack([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
    q_hg, ep_hg, er_hg = solve(armG, p_give_h, R_give_h)
    print(f"给手到交接点: 残差 {ep_hg*1000:.1f} mm, 姿态 {np.degrees(er_hg):.1f}°")
    drive(armG, q_lift, q_hg, 900, g_cmd, 700)
    p_obj_now = d.xpos[obj].copy()
    axis_now = d.xmat[obj].reshape(3, 3)[:, 0].copy()
    print(f"  物块现在 {np.round(p_obj_now*1000,0)} mm, 轴 {np.round(axis_now,2)}")

    # ---------- 受手接 ----------
    # 受手：夹物块上端，工具水平朝 +x（从自己往物块）
    p_recv = p_recv_h
    R_r = R_recv_h
    q_gr_r, ep_gr_r, er_gr_r = solve(armR, p_recv, R_r)
    q_pre_r, _, _ = solve(armR, p_recv - R_r[:, 2] * 0.07, R_r)
    print(f"受手(上端): 目标 {np.round(p_recv*1000,0)}  抓取 {ep_gr_r*1000:.1f}mm "
          f"姿态 {np.degrees(er_gr_r):.1f}°")

    q_home_R = armR.lo + 0.5 * (armR.hi - armR.lo)
    armR.set_q(q_home_R)
    d.qvel[:] = 0
    actR, agR = acts(armR)
    for a in actR:
        d.ctrl[a] = 0
    d.ctrl[agR] = 0.09
    for _ in range(120):
        step()
    drive(armR, q_home_R, q_pre_r, 900, 0.09, 600)
    drive(armR, q_pre_r, q_gr_r, 500, 0.09, 600)
    g_cmd_r = max(0.0, 2 * R_OBJ - 0.008)      # 受手夹得更紧（转动时会滑）
    for _ in range(400):
        for j, a in enumerate(actR):
            d.ctrl[a] = d.qpos[armR.qadr[j]]
        d.ctrl[agR] = g_cmd_r
        step()
    gap_r = float(d.qpos[m.jnt_qposadr[m.joint("gripper").id]])
    print(f"  受手闭合间隙 {gap_r*1000:.1f} mm")

    # ---------- 给手松 ----------
    z_before = float(d.xpos[obj][2])
    for _ in range(600):
        for j, a in enumerate(actG):
            d.ctrl[a] = d.qpos[armG.qadr[j]]
        d.ctrl[agG] = 0.09
        for j, a in enumerate(actR):
            d.ctrl[a] = d.qpos[armR.qadr[j]]
        d.ctrl[agR] = g_cmd_r
        step()
    z_after = float(d.xpos[obj][2])
    handover_ok = abs(z_after - z_before) < 0.03 and z_after > 0.45
    print(f"  给手松开后物块 z {z_before*1000:.0f} -> {z_after*1000:.0f} mm  "
          f"{'✅ 接住了' if handover_ok else '❌ 掉了'}")

    # ---------- 放到固定位置 ----------
    # 放置：受手把物块转回水平、带 15° 倾角放回桌面（和抓取同一套姿态逻辑）
    p_place = np.array([PLACE[0], PLACE[1], TABLE_Z + R_OBJ + 0.002])
    axis_place = np.array([1.0, 0.0, 0.0])
    p_tcp_place = p_place + axis_place * 0.045
    p_tcp_place[2] = max(p_tcp_place[2], TABLE_Z + TIP_OFF + TIP_CLEAR)
    R_place = pose_from(axis_place, 15, baseR - p_tcp_place)
    q_pl, ep_pl, er_pl = solve(armR, p_tcp_place, R_place)
    print(f"放置 IK {ep_pl*1000:.1f}mm 姿态 {np.degrees(er_pl):.1f}°")
    drive(armR, armR.q(), q_pl, 2500, g_cmd_r, 800)
    drive(armR, q_pl, q_pl, 1, 0.09, 400)      # 张开
    drive(armR, q_pl, q_pl + 0.05, 300, 0.09, 300)
    obj_end = d.xpos[obj].copy()
    place_ok = np.linalg.norm(obj_end[:2] - p_place[:2]) < 0.05
    print(f"  末态物块 {np.round(obj_end*1000,0)} mm (目标 {np.round(p_place*1000,0)}) "
          f"{'✅' if place_ok else '❌'}")
    writer.release()
    ren.close()
    print(f"视频: {OUT}")
    print(f"\n结论: 抓取{'OK' if touch>=2 else 'FAIL'} / 抬升{(z_lift-p_obj[2])*1000:.0f}mm / "
          f"交接{'OK' if handover_ok else 'FAIL'} / 放置{'OK' if place_ok else 'FAIL'}")


if __name__ == "__main__":
    main()
