"""把数据集里的一条轨迹在仿真里复现，并录成视频（三路相机并排）。

只新增本文件，不改动项目里任何已有代码。

两种模式
--------
KINEMATIC（默认）: 物块"跟随当时握住它的那只手"。
    手臂 = 数据集关节角（1:1 复现），物块 = 从持有者 TCP 刚体变换过去。
    用来检查轨迹/交接几何是否复现正确（不受接触力影响）。

PHYSICS=1: 物块完全物理自由，夹爪力控闭合，靠接触抓。
    实测：目前抓不住（位置控制下记录间隙≈物块宽度，法向力≈0，一抬就滑）。
    这一环正是要修的，留作对照。

用法:
    python -m expert.replay_episode 0             # 运动学复现 + 录像
    PHYSICS=1 python -m expert.replay_episode 0   # 物理版（会看到物块滑落）
    FAST=1 python -m expert.replay_episode 0      # 不渲染，只打印数值
"""
import os
import sys

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
DATA = os.path.expanduser("~/rjx/piper_x/dataset/piper_20261119_133901")
LIMITS_DEG = [(-150.0, 150.0), (0.0, 180.0), (-170.0, 0.0),
              (-89.0, 89.0), (-89.0, 89.0), (-120.0, 120.0)]
GRIPPER_MAX = 0.0995
TCP_Z = 0.1065
FPS, SUBSTEPS, W, H = 30, 33, 640, 480
TABLE_Z = 0.380
FAST = os.environ.get("FAST", "0") == "1"
PHYSICS = os.environ.get("PHYSICS", "0") == "1"
GRASP_MM = 60.0        # 记录间隙小于这个值 -> 认为该手在"夹住"状态


def pct_to_rad(v, lim):
    return np.radians(lim[0] + (v + 100.0) / 200.0 * (lim[1] - lim[0]))


def T_of(p, R):
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = p
    return M


def load_states(ep):
    """数据集 14 维状态；mujoco 环境没有 pyarrow 时回落到 /tmp/ep{e}_state.npy。"""
    try:
        import pandas as pd
        df = pd.concat([pd.read_parquet(os.path.join(DATA, "data", "chunk-000", f))
                        for f in sorted(os.listdir(os.path.join(DATA, "data", "chunk-000")))
                        if f.endswith(".parquet")], ignore_index=True)
        return np.stack(df["observation.state"].values[df["episode_index"].values == ep])
    except ImportError:
        return np.load(f"/tmp/ep{ep}_state.npy")


def main():
    ep = int(sys.argv[1]) if len(sys.argv) > 1 else 0

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    obj = m.body("target").id
    obj_q = m.jnt_qposadr[m.joint("target_free").id]
    gid = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == obj)
    r_obj = float(m.geom_size[gid][0])

    arms = (("_R", 0), ("", 7))          # 数据集 L -> 仿真 _R（给手）；数据集 R -> 无后缀（受手）
    adr = {}
    for suf in ("_R", ""):
        adr[suf] = dict(
            q=[m.jnt_qposadr[m.joint(f"joint{i}{suf}").id] for i in range(1, 7)],
            g=m.jnt_qposadr[m.joint(f"gripper{suf}").id],
            g1=m.jnt_qposadr[m.joint(f"gripper_joint1{suf}").id],
            g2=m.jnt_qposadr[m.joint(f"gripper_joint2{suf}").id],
            act=[m.actuator(f"act_joint{i}{suf}").id for i in range(1, 7)],
            act_g=m.actuator(f"act_gripper{suf}").id,
            b6=m.body(f"link6{suf}").id,
        )

    def apply_arms(st14, set_gripper_pos=False):
        out = {}
        for suf, off in arms:
            for j, lim in enumerate(LIMITS_DEG):
                d.qpos[adr[suf]["q"][j]] = pct_to_rad(st14[off + j], lim)
            g = float(np.clip(st14[off + 6] / 100.0 * GRIPPER_MAX, 0.0, GRIPPER_MAX))
            if set_gripper_pos:
                d.qpos[adr[suf]["g"]] = g
                d.qpos[adr[suf]["g1"]] = 0.5 * g
                d.qpos[adr[suf]["g2"]] = -0.5 * g
            out[suf] = g
        mujoco.mj_forward(m, d)
        for suf, _ in arms:
            R = d.xmat[adr[suf]["b6"]].reshape(3, 3)
            out[suf] = (out[suf], d.xpos[adr[suf]["b6"]] + R @ np.array([0.0, 0.0, TCP_Z]), R.copy())
        return out

    st = load_states(ep)
    n = len(st)
    print(f"ep{ep}: {n} 帧 = {n / FPS:.1f} s  模式={'PHYSICS' if PHYSICS else 'KINEMATIC'}")

    # ---- 抓取帧 & 物块初始位姿
    giver_g = st[:, 6]
    pick = 0
    for k in np.where(giver_g > 65)[0]:
        low = np.where(giver_g[k:] < 58)[0]
        if len(low):
            pick = int(k + low[0])
            break
    state = apply_arms(st[pick], set_gripper_pos=True)
    _, p_pick, R_pick = state["_R"]

    # ---- 物块姿态由"交接"反推 ----------------------------------------
    # 交接时两只手相距 ~90 mm，物块必须横跨这段距离（各夹一段），
    # 所以物块轴向 ≈ 两手 TCP 连线；中心取两手中点。
    hand = None
    recv_opened = False
    for k in range(pick + 30, n):
        g_recv = st[k, 13]
        if g_recv > 65:
            recv_opened = True
        # 必须"受手先张开过、再和给手同时闭合"才算交接
        if recv_opened and g_recv < GRASP_MM and st[k, 6] < GRASP_MM:
            hand = k
            break
    if hand is None:
        raise RuntimeError("没找到双手同时夹住的帧")
    s2 = apply_arms(st[hand], set_gripper_pos=True)
    _, p_give_h, R_give_h = s2["_R"]
    _, p_recv_h, R_recv_h = s2[""]
    axis_h = p_recv_h - p_give_h
    axis_h /= np.linalg.norm(axis_h)
    center_h = 0.5 * (p_give_h + p_recv_h)
    zc = np.array([0.0, 0.0, 1.0])
    zc = zc - axis_h * (axis_h @ zc)
    zc /= np.linalg.norm(zc)
    yv_h = np.cross(zc, axis_h)
    T_hand = T_of(center_h, np.column_stack([axis_h, yv_h, zc]))
    # 物块相对"给手 TCP"的刚体变换（交接时刻），再经给手变换回抓取时刻
    T_rel_hand = np.linalg.inv(T_of(p_give_h, R_give_h)) @ T_hand
    T_pick = T_of(p_pick, R_pick) @ T_rel_hand

    p_obj0 = T_pick[:3, 3].copy()
    quat0 = np.zeros(4)
    mujoco.mju_mat2Quat(quat0, T_pick[:3, :3].flatten())
    print(f"交接帧 {hand}: 两手相距 {np.linalg.norm(p_recv_h - p_give_h)*1000:.0f} mm")
    print(f"  抓取帧物块轴 vs 给手闭合轴: "
          f"{np.degrees(np.arccos(np.clip(abs(T_pick[:3,0] @ R_pick[:,0]), -1, 1))):.1f}°"
          f"  (应接近 90°)")
    print(f"  抓取帧物块中心 {np.round(p_obj0*1000,0)} mm (桌面 {TABLE_Z*1000:.0f}, r {r_obj*1000:.1f})")
    print(f"抓取帧 {pick}: TCP {np.round(p_pick * 1000, 0)} mm, 物块 {np.round(p_obj0 * 1000, 0)} mm, "
          f"r={r_obj * 1000:.1f} mm")

    def set_obj(p, q):
        d.qpos[obj_q:obj_q + 3] = p
        d.qpos[obj_q + 3:obj_q + 7] = q
        mujoco.mj_forward(m, d)

    set_obj(p_obj0, quat0)
    Robj0 = np.zeros((3, 3))
    mujoco.mju_quat2Mat(Robj0.flatten(), quat0)
    T_obj = T_of(p_obj0, Robj0)

    ren = writer = None
    out_path = ""
    if not FAST:
        import cv2
        os.makedirs(os.path.join(P, "renders"), exist_ok=True)
        out_path = os.path.join(P, "renders", f"replay_ep{ep}.mp4")
        writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W * 3, H))
        ren = mujoco.Renderer(m, H, W)
        cams = ["main_cam", "wrist_cam", "wrist_cam_R"]
        print(f"录制到 {out_path}")

    holder = None
    T_rel = None
    phases = []
    giver_has_opened = False
    recv_has_opened = False

    for k in range(n):
        # 运动学模式下夹爪也必须逐帧写 qpos，否则会冻结在抓取帧的开度（旧视频的 bug）
        state = apply_arms(st[k], set_gripper_pos=not PHYSICS)
        g_give, p_give, R_give = state["_R"]
        g_recv, p_recv, R_recv = state[""]

        give_closed = g_give * 1000 < GRASP_MM
        recv_closed = g_recv * 1000 < GRASP_MM
        if g_give * 1000 > 65:
            giver_has_opened = True
        if g_recv * 1000 > 65:
            recv_has_opened = True

        if PHYSICS:
            for suf, _ in arms:
                for j in range(6):
                    d.ctrl[adr[suf]["act"][j]] = d.qpos[adr[suf]["q"][j]]
                g_rec = state[suf][0]
                d.ctrl[adr[suf]["act_g"]] = 0.0 if g_rec < 0.060 else g_rec
            for _ in range(SUBSTEPS):
                mujoco.mj_step(m, d)
        else:
            # 运动学：物块跟随持有者（不做物理积分，所以不会掉）
            if holder is None and giver_has_opened and give_closed:
                holder = "give"
                T_rel = T_rel_hand
                T_obj = T_of(p_give, R_give) @ T_rel
                phases.append((k, "给手抓住"))
            elif holder == "give" and recv_has_opened and give_closed and recv_closed:
                holder = "recv"
                T_rel = np.linalg.inv(T_of(p_recv, R_recv)) @ T_obj
                phases.append((k, "受手接住"))
            if holder is None:
                set_obj(p_obj0, quat0)
            else:
                T_hold = T_of(p_give, R_give) if holder == "give" else T_of(p_recv, R_recv)
                T_obj = T_hold @ T_rel
                qq = np.zeros(4)
                mujoco.mju_mat2Quat(qq, T_obj[:3, :3].flatten())
                set_obj(T_obj[:3, 3], qq)

        if ren is not None:
            import cv2
            phase = phases[-1][1] if phases else "接近"
            panels = []
            for cam in cams:
                ren.update_scene(d, camera=m.camera(cam).id)
                img = ren.render().copy()
                cv2.putText(img, f"{cam}  ep{ep}  f{k:4d}  {phase}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 0), 1, cv2.LINE_AA)
                panels.append(img)
            writer.write(np.hstack(panels))
        if FAST and k % 100 == 0:
            print(f"  f{k:4d} holder={holder} 给手 {g_give*1000:5.1f} 受手 {g_recv*1000:5.1f}"
                  f" obj {np.round(d.xpos[obj]*1000,0)}")

    if writer is not None:
        writer.release()
        ren.close()

    print("\n阶段:")
    for k, tag in phases:
        print(f"  f{k:4d} ({k/FPS:5.1f}s)  {tag}")
    print(f"末态物块 {np.round(d.xpos[obj]*1000, 0)} mm")
    if not FAST:
        print(f"视频: {out_path}")


if __name__ == "__main__":
    main()
