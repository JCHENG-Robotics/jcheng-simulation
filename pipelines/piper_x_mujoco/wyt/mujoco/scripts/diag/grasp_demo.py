import os as _os, sys as _sys  # _ADDED_SCRIPTS_PATH
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
import os
import sys

import mujoco
import numpy as np

PROJECT = os.path.expanduser("~/wyt/piper_kit/mujoco")
sys.path.insert(0, os.path.join(PROJECT, "config"))
sys.path.insert(0, os.path.join(PROJECT, "scripts"))
import sim_config as sc  # noqa
from common import set_pose  # noqa

XML = os.path.join(PROJECT, "scenes", sc.SIM["scene"]["name"] + ".xml")
T = sc.SIM["scene"]["table"]["top_z"]
OBJ = sc.SIM["object"]
CUBE = np.array([0.40, 0.0, T + OBJ["size"][2]])   # 演示用: 挪到臂前方好抓的位置


def make_model():
    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    set_pose(m, d, [0, 0, 0, 0, 0, 0], 0.0)
    mujoco.mj_forward(m, d)
    return m, d


def tcp(m, d):
    a = d.xpos[m.body("gripper_link1").id]
    b = d.xpos[m.body("gripper_link2").id]
    return 0.5 * (a + b)


def tool_R(m, d):
    return d.xmat[m.body("link6").id].reshape(3, 3)


def quat_to_mat(q):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.asarray(q, float) / np.linalg.norm(q))
    return R.reshape(3, 3)


def ik(m, d, target_p, target_R, q0, iters=2000, tol=2e-4):
    arm_names = {f"joint{k}" for k in range(1, 7)}
    dofs = [m.jnt_dofadr[i] for i in range(m.njnt)
            if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) or "") in arm_names]
    q = np.array(q0, float)
    jacp = np.zeros((3, m.nv))
    jacr = np.zeros((3, m.nv))
    bid = m.body("link6").id
    for it in range(iters):
        d.qpos[dofs] = q
        mujoco.mj_forward(m, d)
        p = tcp(m, d)
        R = tool_R(m, d)
        ep = target_p - p
        Re = target_R @ R.T
        qe = np.zeros(4)
        mujoco.mju_mat2Quat(qe, Re.reshape(9))
        if qe[0] < 0:
            qe = -qe
        er = 2.0 * qe[1:] * np.sign(qe[0] + 1e-12)
        err = np.concatenate([ep, 0.03 * er])
        if np.linalg.norm(ep) < tol and np.linalg.norm(er) < 0.02:
            break
        mujoco.mj_jac(m, d, jacp, jacr, p, bid)
        J = np.vstack([jacp[:, dofs], jacr[:, dofs]])
        lam = 1e-4
        dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
        q = q + np.clip(dq, -0.06, 0.06)
        lo = m.jnt_range[[m.joint(f"joint{k+1}").id for k in range(6)], 0]
        hi = m.jnt_range[[m.joint(f"joint{k+1}").id for k in range(6)], 1]
        q = np.clip(q, lo, hi)
    return q, np.linalg.norm(ep), np.linalg.norm(er)


def main():
    m, d = make_model()
    m.opt.timestep = 0.001
    R_down = np.diag([1.0, -1.0, -1.0])   # 工具轴 +z -> 世界 -z(朝下)

    waypoints = {
        "home":     (np.array([0.30, 0.0, 0.60]), R_down),
        "pre":      (CUBE + np.array([0.0, 0.0, 0.16]), R_down),
        "grasp":    (CUBE + np.array([0.0, 0.0, 0.005]), R_down),
        "lift":     (CUBE + np.array([0.0, 0.0, 0.16]), R_down),
        "transfer": (CUBE + np.array([0.0, -0.20, 0.16]), R_down),
    }
    q = np.zeros(6)
    poses = {}
    print("== IK 求解 ==")
    for name in ("home", "pre", "grasp", "lift", "transfer"):
        p, R = waypoints[name]
        q, ep, er = ik(m, d, p, R, q)
        poses[name] = q.copy()
        print(f"  {name:<9} 位置误差 {ep*1000:.2f} mm  姿态误差 {er:.3f} rad  q={np.round(q,2)}")

    # ---- 执行轨迹 ----
    d.qpos[:] = 0
    d.ctrl[:] = 0
    jid = m.joint("target_free").id
    d.qpos[m.jnt_qposadr[jid]:m.jnt_qposadr[jid] + 3] = CUBE
    d.qpos[m.jnt_qposadr[jid] + 3:m.jnt_qposadr[jid] + 7] = [1, 0, 0, 0]
    mujoco.mj_forward(m, d)
    for _ in range(500):
        mujoco.mj_step(m, d)
    qpos0 = d.qpos.copy()
    adr = [m.jnt_qposadr[m.joint(f"joint{k+1}").id] for k in range(6)]
    cid = [m.actuator(f"act_joint{k+1}").id for k in range(6)]
    gid = m.actuator("act_gripper").id
    obj_bid = m.body("target").id
    obj0 = d.xpos[obj_bid].copy()

    # 夹爪 ctrl = 两指总开口(m)。物块 30mm -> 目标开口 26mm 才能夹住
    segs = [("home", 2.0, 0.050), ("pre", 2.5, 0.050), ("grasp", 2.0, 0.050),
            ("grasp", 1.2, 0.026), ("lift", 2.5, 0.026),
            ("transfer", 2.5, 0.026), ("transfer", 1.0, 0.050)]
    max_pen = 0.0
    selfcols = set()
    max_track = 0.0
    max_lift = 0.0
    warn0 = {w: d.warning[w].number for w in range(mujoco.mjtWarning.mjNWARNING)}
    cur = np.zeros(6)
    grip = 0.0
    t = 0.0
    for tgt_name, dur, grip_tgt in segs:
        qs = cur.copy()
        qe = poses[tgt_name]
        n = int(dur / m.opt.timestep)
        for k in range(n):
            s = (k + 1) / n
            s = s * s * (3 - 2 * s)          # 平滑插值
            cur = qs + (qe - qs) * s
            grip += (grip_tgt - grip) * min(1.0, 4.0 * m.opt.timestep / max(dur, 1e-6) * 6)
            d.ctrl[cid] = cur
            d.ctrl[gid] = grip
            mujoco.mj_step(m, d)
            t += m.opt.timestep
            max_track = max(max_track, float(np.abs(d.qpos[adr] - cur).max()))
            max_lift = max(max_lift, float(d.xpos[obj_bid][2] - obj0[2]))
            if k == n - 1:
                fa = d.xpos[m.body("gripper_link1").id]
                fb = d.xpos[m.body("gripper_link2").id]
                gap = float(np.linalg.norm(fa - fb)) * 1000
                cz = float(d.xpos[obj_bid][2])
                ncube = sum(1 for c in range(d.ncon)
                            if "target" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[d.contact[c].geom1]) or "",
                                            mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[d.contact[c].geom2]) or ""))
                print(f"      [{tgt_name}] 指间距 {gap:5.1f} mm  物块z {cz*1000:6.1f} mm  与物块接触数 {ncube}  ctrl_grip={d.ctrl[gid]:.3f}")
            for c in range(d.ncon):
                con = d.contact[c]
                n1 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[con.geom1]) or ""
                n2 = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[con.geom2]) or ""
                max_pen = max(max_pen, float(con.dist))
                if not (n1.startswith("gripper_link") or n2.startswith("gripper_link")):
                    if not (n1 == "table" or n2 == "table"):
                        selfcols.add(tuple(sorted((n1, n2))))

    # 成功判据要看"过程中最大抬升", 而不是轨迹结束(结束已释放)
    obj_lift = max_lift * 1000
    drift = np.linalg.norm(d.xpos[obj_bid][:2] - obj0[:2]) * 1000
    wn = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_WARNING, w) if False else w:
          d.warning[w].number - warn0[w] for w in range(mujoco.mjtWarning.mjNWARNING)}

    print("\n== 执行结果 ==")
    print(f"  物块抬升      {obj_lift:+.1f} mm     (成功判据 > 30 mm)")
    print(f"  物块水平漂移  {drift:.1f} mm  (结束态, 含释放后位置)")
    print(f"  最大穿透深度  {max_pen*1000:.2f} mm  (负值=穿透, 正常应 > -1)")
    print(f"  最大跟踪误差  {np.degrees(max_track):.2f} deg")
    print(f"  非预期接触对  {sorted(selfcols) if selfcols else '无'}")
    print(f"  警告增量      BADQACC={wn.get(0,0)} BADCONTACT={wn.get(2,0)} BADLYCOND={wn.get(3,0)}")
    print(f"  仿真总时长    {t:.2f} s")


if __name__ == "__main__":
    main()
