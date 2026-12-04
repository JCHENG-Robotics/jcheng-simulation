#!/usr/bin/env python3
"""Replay recorded PiPER episodes using only the frozen GraspEnv physics.

The checked-in scenes are the kit baseline. ``--scene-variant analysis``
materialises the documented analysis scene under ``runs/<out>/scene_analysis``
(the 1124-100 64/101 replay: 44 mm box, 28.5 mm closed pad gap) and compiles it,
so the box inertia and collision bounds match an XML-authored variant.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import traceback

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "mujoco"
PYTHON = Path(os.environ.get("PIPER_REPLAY_PYTHON", sys.executable)).expanduser()
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
os.environ.setdefault("__GL_SHADER_DISK_CACHE", "0")
if "--offscreen" in sys.argv or "--videos" in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "egl")
sys.path.insert(0, str(PROJECT))
import mujoco as mj
import numpy as np
import pandas as pd
from kit_goal import TrayPlacement, scene_for_goal, tray_geometry
from envs.grasp_env import GraspEnv, state_to_ctrl, LIMITS_DEG

TABLE_Z = 0.380


def allowed_output(path):
    p = Path(path).expanduser().resolve()
    if not p.is_relative_to(ROOT / "runs"):
        raise ValueError(f"Output must be under {ROOT / 'runs'}: {p}")
    p.mkdir(parents=True, exist_ok=True)
    return p


def runtime_check():
    if Path(sys.executable).resolve() != PYTHON.resolve():
        raise RuntimeError(f"Use only {PYTHON}; got {sys.executable}")
    if mj.__version__ != "3.17.0":
        raise RuntimeError(f"Expected MuJoCo 3.17.0, got {mj.__version__}")


class ReplayEnv(GraspEnv):
    """Keep inherited step() physics, omit only its expensive camera observations."""
    def observe(self):
        return {"state": self.d.qpos.copy()}


def load_episodes(root, selected=None):
    root = Path(root).expanduser().resolve()
    info = json.loads((root / "meta/info.json").read_text())
    if info["fps"] != 30 or info["features"]["action"]["shape"] != [14]:
        raise ValueError("Expected 30 fps and 14-dimensional action")
    parts = sorted((root / "data").rglob("*.parquet"))
    df = pd.concat([pd.read_parquet(p, columns=["episode_index", "frame_index", "action", "observation.state"]) for p in parts])
    wanted = set(selected) if selected is not None else None
    episodes = {}
    for eid, g in df.groupby("episode_index"):
        eid = int(eid)
        if wanted is not None and eid not in wanted:
            continue
        g = g.sort_values("frame_index")
        # Shape/finite validation belongs to the per-episode try/except below.
        episodes[eid] = (np.stack(g["action"]).astype(float),
                         np.stack(g["observation.state"]).astype(float),
                         g["frame_index"].to_numpy())
    expected = sorted(wanted if wanted is not None else range(info["total_episodes"]))
    return episodes, expected, info


def joint_adr(m, name):
    return int(m.jnt_qposadr[m.joint(name).id])


def set_arm_state(m, d, state):
    ctrl = state_to_ctrl(state)
    d.ctrl[:] = ctrl
    for suffix, base in (("", 0), ("_R", 7)):
        for j in range(6):
            d.qpos[joint_adr(m, f"joint{j+1}{suffix}")] = ctrl[base+j]
        opening = ctrl[base+6]
        d.qpos[joint_adr(m, "gripper"+suffix)] = opening
        # Exact equality polycoefs in frozen robot_{left,right}.xml.
        d.qpos[joint_adr(m, "gripper_joint1"+suffix)] = 0.5*opening
        d.qpos[joint_adr(m, "gripper_joint2"+suffix)] = -0.5*opening
    d.qvel[:] = 0
    mj.mj_forward(m, d)


def fingers(m):
    return [np.flatnonzero((m.geom_bodyid == m.body(f"gripper_link{k}_R").id) & (m.geom_contype != 0)) for k in (1, 2)]


def finger_centers(d, groups):
    return np.array([d.geom_xpos[g].mean(axis=0) for g in groups])


def fk(m, d, state, groups):
    mj.mj_resetData(m, d)
    set_arm_state(m, d, state)
    p1, p2 = finger_centers(d, groups)
    return (p1+p2)/2, p2-p1


def grasp_segment(actions, states):
    mask = (actions[:, 6] < 20) & (states[:, 6] > 30)
    hits = np.flatnonzero(mask)
    if not len(hits):
        return {"t_c": None, "t_g": None, "t_release": None, "hold_pct": None}
    tc = int(hits[0]); tg = tc+10
    if tg >= len(actions):
        raise ValueError(f"t_c+10={tg} beyond episode length {len(actions)}")
    # End of the requested action<20 holding condition. Do not invent a release.
    opens = np.flatnonzero(actions[tc+1:, 6] >= 20)
    tr = tc+1+int(opens[0]) if len(opens) else None
    end = tr if tr is not None else len(actions)
    if end <= tg:
        raise ValueError("Holding segment shorter than stabilization delay")
    hold = states[tc:end, 6][mask[tc:end]]
    return dict(t_c=tc, t_g=tg, t_release=tr, hold_pct=float(np.median(hold)))


def goal_geometry(m, mode="frame"):
    if mode == "tray":
        return tray_geometry(m)
    # Derive inner edges from actual line box centers and half widths.
    x0, x1, y0, y1 = [m.geom(n).id for n in ("line_x0", "line_x1", "line_y0", "line_y1")]
    bounds = [float(m.geom_pos[x0,0]+m.geom_size[x0,0]),
              float(m.geom_pos[x1,0]-m.geom_size[x1,0]),
              float(m.geom_pos[y0,1]+m.geom_size[y0,1]),
              float(m.geom_pos[y1,1]-m.geom_size[y1,1])]
    center = [(bounds[0]+bounds[1])/2, (bounds[2]+bounds[3])/2]
    return dict(inner_xy=bounds, actual_center_xy=center,
                reference_center_xy=center.copy())


def initialize(env, state, xy, yaw):
    m, d = env.m, env.d
    mj.mj_resetData(m, d)
    set_arm_state(m, d, state)
    a = joint_adr(m, "target_free")
    d.qpos[a:a+7] = [xy[0], xy[1], TABLE_Z+0.0225+0.002, np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
    mj.mj_forward(m, d)
    # No reset() call: it renders and settles before we could set the box yaw.
    for _ in range(200):
        mj.mj_step(m, d)
    mj.mj_forward(m, d)
    env.obj_z0 = float(d.xpos[env.obj_body,2])
    env.step_count = 0


def contact_flags(m, d, groups):
    target = m.geom("target_geom").id
    touched = [False, False]
    for c in d.contact:
        if target not in (c.geom1, c.geom2) or c.dist > 0:
            continue
        other = c.geom2 if c.geom1 == target else c.geom1
        for k, group in enumerate(groups):
            if other in group:
                touched[k] = True
    return touched


def failure_reason(r, mode="frame"):
    if r["status"] == "error": return "运行报错："+r["error"]
    if r["status"] == "no_grasp": return "没找到方案指定的夹持段，未做物理回放。"
    if r["placed"]:
        return ("成功：盒子松开，在托盘放盒区内平放满 15 帧。" if mode == "tray"
                else "成功：盒子松开、中心在内框内且平放。")
    if mode == "tray" and r["on_tray_tilted"]:
        return "盒子碰到了托盘，但没有平放进放盒区。"
    if r["dropped"]: return "盒子掉出桌面（中心高度低于 0.30 米）。"
    if not r["picked"]: return "没满足双指接触且底面抬高 3 厘米：未成功夹起。"
    if r["final_any_finger_contact"]: return "夹起过，但最后仍有手指碰着盒子，未完成松手放置。"
    if not r["final_in_inner"]:
        return ("夹起过但最终放偏，盒子中心在托盘放盒区以外。" if mode == "tray"
                else "夹起过但最终放偏，盒子中心在红框内沿以外。")
    if not r["final_flat"]: return "夹起过但最终盒子没有平放（倾斜至少 15 度）。"
    if mode == "tray" and not r["tray_floor_height_ok"]:
        return "盒底没有到达托盘底板高度的 ±5 毫米范围。"
    if mode == "tray":
        return "盒子未连续 15 帧满足托盘放置条件。"
    return "最终放置条件未全部满足。"


def apply_bench_dz(env, dz):
    """Shift the bench as one group: table, tray and the box spawn height."""
    if not dz:
        return
    global TABLE_Z
    TABLE_Z = TABLE_Z + dz
    for name in ("table", "tray"):
        body = env.m.body(name)
        env.m.body_pos[body.id][2] += dz
    mj.mj_forward(env.m, env.d)


SCENE_VARIANTS = {
    "baseline": None,
    "analysis": {
        "target_size_line": (
            'type="box" size="0.0620 0.0410 0.0225" mass="0.05"',
            'type="box" size="0.0640 0.0430 0.0220" mass="0.05"',
        ),
        "pad_z": ("0.0140", "0.01575"),  # closed pad gap 25 -> 28.5 mm
        "target_size_m": (0.0640, 0.0430, 0.0220),
    },
}

ANALYSIS_PARTS = ("robot_left.xml", "robot_right.xml", "table.xml", "main_cam.xml", "tray.xml")


def write_analysis_scene(project, out, goal):
    """Materialise the analysis scene under the run output and return its path.

    The 64/101 baseline used an XML variant, not a post-compile model edit: the
    box was 128 x 86 x 44 mm and both pad collider rows sat at z=0.01575
    (closed gap 28.5 mm instead of 25 mm). Compiling a real XML keeps the box
    inertia and collision bounds identical to that run.

    The checked-in scene and parts are copied; only those two values change.
    Everything is written under ``runs/<out>/scene_analysis`` (git-ignored).
    """
    spec = SCENE_VARIANTS["analysis"]
    src_scene = project / "scenes" / scene_for_goal(goal)
    dst = out / "scene_analysis"
    (dst / "parts").mkdir(parents=True, exist_ok=True)
    text = src_scene.read_text()
    text = text.replace('meshdir="../../agx_arm_urdf"',
                        f'meshdir="{project.parent / "agx_arm_urdf"}"')
    text = text.replace('file="../parts/', 'file="parts/')
    old, new = spec["target_size_line"]
    if text.count(old) != 1:
        raise RuntimeError(f"analysis variant: expected one target_geom line in {src_scene.name}")
    text = text.replace(old, new)
    (dst / "scene.xml").write_text(text)
    for name in ANALYSIS_PARTS:
        body = (project / "parts" / name).read_text()
        if name.startswith("robot_"):
            _old, _new = spec["pad_z"]
            for x in ("-0.0135", "+0.0135"):
                needle = f'pos="{x} -0.0121 {_old}"'
                if body.count(needle) != 2:
                    raise RuntimeError(f"analysis variant: expected two pad lines {needle} in {name}")
                body = body.replace(needle, f'pos="{x} -0.0121 {_new}"')
        (dst / "parts" / name).write_text(body)
    return dst / "scene.xml"


def replay_episode(env, eid, actions, states, frames, out=None, goal_mode="frame",
                   arm_source="state", gap_warn_deg=2.0, gap_strict=False):
    started = time.monotonic()
    r = dict(episode=eid, frames=len(actions), status="ok", picked=False, placed=False, dropped=False,
             final_err_xy=None, release_xy=None, joint_rms_deg=None, gripper_rms_mm=None,
             initial_xy=None, initial_yaw_rad=None, arm_source=arm_source)
    if actions.shape != states.shape or actions.ndim != 2 or actions.shape[1] != 14:
        raise ValueError(f"Invalid action/state shapes {actions.shape}, {states.shape}")
    if not np.isfinite(actions).all() or not np.isfinite(states).all():
        raise ValueError("Nonfinite action/state")
    if not np.array_equal(frames, np.arange(len(frames))):
        raise ValueError("Frame indices are missing or duplicated")
    r.update(grasp_segment(actions, states))
    if r["t_c"] is None:
        r["status"] = "no_grasp"; r["reason"] = failure_reason(r, goal_mode)
        return r
    m, d = env.m, env.d
    groups = fingers(m); kd = mj.MjData(m)
    mid, close = fk(m, kd, states[r["t_g"]], groups)
    yaw = float((np.arctan2(close[1], close[0])+np.pi) % np.pi - np.pi/2)
    # Local y is the 8.2 cm short side; local x is perpendicular to closing.
    r.update(initial_xy=mid[:2].tolist(), initial_yaw_rad=yaw,
             initial_yaw_deg=float(np.degrees(yaw)), grasp_fk_mid_xyz=mid.tolist())
    tg = r["t_g"]
    span = np.asarray([hi - lo for lo, hi in LIMITS_DEG], dtype=float)
    gap_deg = (actions[tg, :6] - states[tg, :6]) / 200.0 * span
    max_gap = float(np.abs(gap_deg).max()) if gap_deg.size else 0.0
    pad_action = fk(m, kd, actions[tg], groups)[0]
    r.update(action_state_gap_deg_at_tg=gap_deg.tolist(),
             action_state_gap_max_deg_at_tg=max_gap,
             action_state_pad_mm_at_tg=float((pad_action[2] - mid[2]) * 1000))
    if max_gap > gap_warn_deg:
        warning = (f"action-state gap {max_gap:.2f} deg > {gap_warn_deg:.2f} deg at t_g; "
                   f"use --arm-source state")
        r["action_state_gap_warning"] = warning
        print(f"WARNING ep{eid}: {warning}", flush=True)
        if gap_strict:
            r["status"] = "gap_rejected"; r["reason"] = warning
            return r
    if r["t_release"] is not None:
        release, _ = fk(m, kd, states[r["t_release"]], groups)
        r["release_xy"] = release[:2].tolist()
        r["release_xyz"] = release.tolist()
    initialize(env, states[0], mid[:2], yaw)
    initial_qpos = d.qpos.copy()
    qpos = []; angles = []; grips = []; positions = []; quats = []; contacts = []; bottoms=[]
    qadr = [joint_adr(m, f"joint{j}_R") for j in range(1,7)]
    gadr = joint_adr(m, "gripper_R"); objadr = joint_adr(m, "target_free")
    bid = m.body("target").id; gid = m.geom("target_geom").id
    first = {}; goal = goal_geometry(m, goal_mode); pad_dists = []; xmin,xmax,ymin,ymax = goal["inner_xy"]
    tray = TrayPlacement(m, goal) if goal_mode == "tray" else None
    tray_row = {}
    reference_goal = np.asarray(goal["actual_center_xy"], dtype=float)
    for t, (action, state) in enumerate(zip(actions, states)):
        cmd = action if arm_source == "action" else np.r_[state[:6], action[6], state[7:13], action[13]]
        env.step(cmd)  # inherited frozen control, clipping and all 33 physics steps
        # Refresh derived poses/contacts so stored qpos and measured state coincide.
        mj.mj_forward(m, d)
        if not np.isfinite(d.qpos).all(): raise RuntimeError(f"Nonfinite qpos at frame {t}")
        p = d.xpos[bid].copy(); R = d.xmat[bid].reshape(3,3)
        bottom = float(p[2]-np.abs(R[2]) @ m.geom_size[gid])
        touch = contact_flags(m,d,groups)
        if t == r['t_g']:
            _act = [g for g in range(m.ngeom) if m.geom_group[g] == 3
                    and m.body(m.geom_bodyid[g]).name.endswith('_R')]
            _mid_z = float(np.mean([d.geom_xpos[g][2] for g in _act])) * 1000
            _gz = m.geom('target_geom').id
            r['pad_z_at_tg_mm'] = _mid_z
            r['box_centre_z_mm'] = float(d.xpos[bid][2]) * 1000
            r['box_half_h_mm'] = float(m.geom_size[_gz][2]) * 1000
            r['pads_above_box_top_mm'] = _mid_z - (float(d.xpos[bid][2]) + float(m.geom_size[_gz][2])) * 1000
        _pads = [g for g in range(m.ngeom) if m.geom_group[g] == 3]
        _dist = min(float(mj.mj_geomDistance(m, d, g, gid, 1.0, None)) for g in _pads)
        if t >= (r["t_c"] or 0):
            pad_dists.append((t, _dist))
        if tray is not None:
            tray_row = tray.update(
                m, d, inside=bool(xmin <= p[0] <= xmax and ymin <= p[1] <= ymax),
                bottom=bottom, tilt=float(np.degrees(np.arccos(np.clip(R[2,2], -1, 1)))), touch=touch)
            for key in ("placed", "on_tray_tilted"):
                if tray_row[key]: first.setdefault(key,t)
        picked = all(touch) and bottom-TABLE_Z > 0.03
        dropped = p[2] < 0.30
        if picked: r["picked"] = True; first.setdefault("picked",t)
        if dropped: r["dropped"] = True; first.setdefault("dropped",t)
        qpos.append(d.qpos.copy()); angles.append(d.qpos[qadr].copy()); grips.append(d.qpos[gadr])
        positions.append(p); quats.append(d.qpos[objadr+3:objadr+7].copy()); contacts.append(touch); bottoms.append(bottom)
    qpos=np.asarray(qpos); angles=np.asarray(angles); grips=np.asarray(grips)
    positions=np.asarray(positions); contacts=np.asarray(contacts,dtype=bool)
    actual = np.stack([state_to_ctrl(s) for s in states])
    rms = np.sqrt(np.mean(np.degrees(angles-actual[:,7:13])**2,axis=0))
    grms = float(np.sqrt(np.mean(((grips-actual[:,13])*1000)**2)))
    tilt = float(np.degrees(np.arccos(np.clip(d.xmat[bid].reshape(3,3)[2,2],-1,1))))
    inside = bool(xmin <= p[0] <= xmax and ymin <= p[1] <= ymax)
    flat = tilt < 15
    # Conservatively require neither finger touching for "not held".
    placed = bool(not any(touch) and inside and flat)
    r.update(placed=placed, final_err_xy=float(np.linalg.norm(p[:2]-reference_goal)),
             final_err_actual_center_xy=float(np.linalg.norm(p[:2]-goal["actual_center_xy"])),
             joint_rms_deg=rms.tolist(), gripper_rms_mm=grms, final_box_xyz=p.tolist(),
             final_tilt_deg=tilt, final_in_inner=inside, final_flat=flat,
             final_any_finger_contact=bool(any(touch)), first=first,
             max_bottom_lift_cm=float((np.max(bottoms)-TABLE_Z)*100),
             both_contact_frames=int(np.all(contacts,axis=1).sum()),
             min_pad_box_dist_mm=(min(pad_dists, key=lambda kv: kv[1])[1]*1000 if pad_dists else None),
             min_pad_box_frame=(min(pad_dists, key=lambda kv: kv[1])[0] if pad_dists else None),
             pad_dist_first_mm=(pad_dists[0][1]*1000 if pad_dists else None),
             pad_dist_last_mm=(pad_dists[-1][1]*1000 if pad_dists else None),
             grasp_window_frames=len(pad_dists),
             box_init_z_mm=float(d.xpos[bid][2]*1000),
             physics_dt=float(m.opt.timestep), substeps=env.n_sub,
             elapsed_s=time.monotonic()-started)
    r.update(tray_row)
    r["reason"]=failure_reason(r, goal_mode)
    if out is not None:
        dest=allowed_output(Path(out)/"traj")/f"ep{eid:02d}.npz"
        np.savez_compressed(dest,qpos=qpos,initial_qpos=initial_qpos,angles_rad=angles,
            gripper_m=grips,box_xyz=positions,box_quat_wxyz=np.array(quats),finger_contact=contacts,
            box_bottom_z=np.array(bottoms),actions=actions,real_state=states,
            frame_index=frames,fps=np.array(30),joint_names=np.array([m.joint(j).name for j in range(m.njnt)]),
            joint_qposadr=m.jnt_qposadr.copy(),result_json=np.array(json.dumps(r,ensure_ascii=False)))
    return r


def aggregate(records, goal):
    reference_goal=np.asarray(goal["actual_center_xy"],dtype=float)
    valid=[r for r in records if r["status"]=="ok"]
    release=np.array([r["release_xy"] for r in valid if r["release_xy"] is not None])
    out=dict(total=len(records),simulated=len(valid),counts={k:sum(bool(r.get(k)) for r in records) for k in ("picked","placed","dropped")},
             no_grasp=sum(r["status"]=="no_grasp" for r in records),errors=sum(r["status"]=="error" for r in records),
             rms_episode_ids=[r["episode"] for r in valid],goal=goal)
    if "floor_z" in goal:
        out["counts"]["on_tray_tilted"] = sum(bool(r.get("on_tray_tilted")) for r in records)
    if valid:
        jr=np.array([r["joint_rms_deg"] for r in valid]); gr=np.array([r["gripper_rms_mm"] for r in valid])
        out.update(joint_rms_median_deg=np.median(jr,axis=0).tolist(),joint_rms_max_deg=jr.max(axis=0).tolist(),
                   gripper_rms_median_mm=float(np.median(gr)),gripper_rms_max_mm=float(gr.max()))
    if len(release):
        mean=release.mean(axis=0)
        out["release"]=dict(n=len(release),mean_xy=mean.tolist(),std_xy=release.std(axis=0).tolist(),
            min_xy=release.min(axis=0).tolist(),max_xy=release.max(axis=0).tolist(),
            offset_reference_cm=((mean-reference_goal)*100).tolist(),
            offset_actual_cm=((mean-goal["actual_center_xy"])*100).tolist(),
            distance_reference_cm=float(np.linalg.norm(mean-reference_goal)*100),
            distance_actual_cm=float(np.linalg.norm(mean-goal["actual_center_xy"])*100))
    return out


def write_reports(out, payload):
    out=allowed_output(out); records=payload["results"]; a=payload["summary"]
    (out/"results.json").write_text(json.dumps(payload,ensure_ascii=False,indent=2,allow_nan=False)+"\n")
    counts=a["counts"]; n=a["total"]
    lines=[f"# {Path(payload['data']).name} 真机示范仿真回放核对", "",f"共登记 {n} 条；实际回放 {a['simulated']} 条；找不到夹持段 {a['no_grasp']} 条；报错 {a['errors']} 条。",
        f"夹起 picked：{counts['picked']}/{n}（{counts['picked']/n:.1%}）；最终放好 placed：{counts['placed']}/{n}（{counts['placed']/n:.1%}）；掉出桌面 dropped：{counts['dropped']} 条。",
        "这些是独立判定，不是四个互斥类别；no_grasp 没有猜位置，也没有伪造轨迹。", "",
        "## 机械臂跟随得怎样", "", "RMS 可以理解为整段动作的典型偏差；先逐条算，再报告这些数的中位数和最大值。", "", "| 关节 | 中位数（度） | 最大值（度） |", "|---|---:|---:|"]
    if a["simulated"]:
        for j,(med,mx) in enumerate(zip(a["joint_rms_median_deg"],a["joint_rms_max_deg"]),1): lines.append(f"| J{j} | {med:.3f} | {mx:.3f} |")
        lines.extend(["",f"夹爪开口偏差：中位数 {a['gripper_rms_median_mm']:.2f} mm，最大 {a['gripper_rms_max_mm']:.2f} mm。",
                      "相同帧号比较，不平移动作时间，也不消除延迟。夹爪使用主开度关节，另存双指接触记录。"])
    lines.extend(["", "## 红框位置核对", ""])
    if "release" in a:
        rr=a["release"]; fmt=lambda v: ", ".join(f"{x:.5f}" for x in v)
        lines += [f"有 {rr['n']} 条能定位松手。均值 xy=({fmt(rr['mean_xy'])}) m；标准差=({fmt(rr['std_xy'])}) m。",
            f"散点范围：最小 xy=({fmt(rr['min_xy'])}) m，最大 xy=({fmt(rr['max_xy'])}) m。",
            f"相对 XML 读出的内沿中心 ({fmt(a['goal']['actual_center_xy'])}) m，均值偏移 (x,y)=({fmt(rr['offset_actual_cm'])}) cm，总距离 {rr['distance_actual_cm']:.2f} cm。",
            "x、y 的正负方向按仿真坐标，不擅自叫成画面左右。",
            "这是用关节记录和仿真手指形状反推的松手点，不是相机测量出的红框中心；不能单凭这个数断定红框该挪多少。"]
    lines += ["",f"XML 内沿范围 [xmin,xmax,ymin,ymax]：{a['goal']['inner_xy']}；实际中心：{a['goal']['actual_center_xy']}。",
        "placed 按 XML 内沿判断；final_err_xy 及统计偏差均使用从本次模型读出的内沿中心，不再写死坐标。",
        "", "## 约 36% 开度的示范", ""]
    unusual=[r for r in records if r.get("hold_pct") is not None and 30 <= r["hold_pct"] <= 45]
    lines += [f"ep{r['episode']:02d}：hold_pct={r['hold_pct']:.2f}%，t_c={r['t_c']}，t_g={r['t_g']}，松手帧={r['t_release']}；{r['reason']}" for r in unusual] or ["无。"]
    lines += ["", "## 每条失败原因", ""]
    lines += [f"- ep{r['episode']:02d}：{r['reason']}" for r in records if not r.get("placed")]
    lines += ["", "## 口径与边界", "", f"- 手臂指令源={payload.get('arm_source','state')}（state=实测位姿，action=下发目标）；夹爪始终用 action。只省掉不参与物理的相机观察；场景变体={payload.get('scene_variant','baseline')}（baseline=仓库 kit 场景 124×82×45 mm 盒/25 mm 垫片；analysis=分析场景 128×86×44 mm 盒/28.5 mm 垫片），场景文件={payload.get('scene_file','')}，未改控制器、摩擦或碰撞参数。",
        "- 夹持起点：action[6]<20 且 state[6]>30；稳定帧=t_c+10；松手帧是后续 action[6] 首次回到 >=20 的帧。hold_pct 取这段内满足夹持条件的实际开度中位数。",
        "- picked：某帧双指均接触盒子且盒子最低点比桌面高 >3 cm。placed：末帧两指均不接触、中心在实际内沿且 z 轴倾角 <15 度。此标准只要求中心在框内，不要求整盒完全在框内。",
        "- dropped：任一帧盒子中心 z<0.30 m；失败原因是按轨迹条件给出的现象，不等于已证实根因。",
        "- 33 个 1 ms 物理步对应一帧，实际物理频率约 30.303 Hz，比 30 Hz 快约 1%；沿用环境原值，未改。",
        "- 录好的 qpos 是逐帧全部关节和盒子姿态。观看只写 qpos 并 mj_forward，不重新算物理。",
        "- 贴图场景除外观还含静态篮子等额外几何；默认只显示录好的轨迹，因此不影响统计。--live 始终用统计时的无贴图场景。",
        "- 桌面窗口及按键需 wyt 在 RustDesk 最终确认；Codex 不从 SSH 弹窗口。", ""]
    if payload.get("goal") == "tray":
        lines = [line.replace("红框", "托盘放盒区").replace(
            "placed：末帧两指均不接触、中心在实际内沿且 z 轴倾角 <15 度。",
            "placed：两指均不接触、中心在放盒区内、盒底离底板 ±5 毫米以内且倾角 <15 度，连续 15 帧。")
            for line in lines]
        lines.insert(4, f"碰到托盘但未放平 on_tray_tilted：{counts['on_tray_tilted']} 条。")
    (out/"summary.md").write_text("\n".join(lines))
    successes=[r["episode"] for r in records if r.get("placed")]
    failures=[r["episode"] for r in records if not r.get("placed") and r["status"]=="ok"]
    skipped=[r["episode"] for r in records if r["status"]!="ok"]
    how=["# 在 5090 桌面看回放", "", "1. 用 RustDesk 连到 5090 桌面，在这个桌面里打开终端。", "2. 复制下面的整行命令（从桌面运行，不从 SSH 开窗口）：", "", "```bash",
        f"{PYTHON} -B {ROOT}/tools/view_replay.py --run {out} --episode {successes[0] if successes else next((r['episode'] for r in records if r['status']=='ok'),0)}", "```", "",
        "3. 空格暂停/继续；右/左箭头下一条/上一条；R 从头播放；+/- 调到 0.25～4 倍速度。鼠标拖动旋转、滚轮缩放。",
        "4. 加 --only-failed 只在失败的可播放条目之间切换。终端显示编号、帧号和判定；每条末尾停住，右箭头继续。", "",
        f"建议先看两条成功：{successes[:2] if successes else '没有成功条目，不能提供成功示例'}。",
        f"失败可回放条目（全部）：{failures}。",f"约36%开度：{[r['episode'] for r in unusual]}。",
        f"没有轨迹的条目：{skipped}（夹持未检出或运行报错；原因见 results.json）。",
        "", "--live 会按相同初始化和原始动作重新算物理，使用无贴图场景；默认观看录好的结果更适合核对统计。", "",
        "离屏自测可在 SSH 中运行（不弹窗）：", "", "```bash",
        f"MUJOCO_GL=egl {PYTHON} -B {ROOT}/tools/view_replay.py --run {out} --episode {successes[0] if successes else 0} --offscreen --frames auto", "```", ""]
    (out/"怎么看.md").write_text("\n".join(how))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data",default=str(Path.home()/"dataset/1123-50"))
    ap.add_argument("--episodes",type=int,nargs="+")
    ap.add_argument("--out",required=True)
    ap.add_argument("--videos",type=int,default=0)
    ap.add_argument("--goal",choices=("frame","tray"),default="frame")
    ap.add_argument("--arm-source",choices=("state","action"),default="state",
                    help="arm joint command source; gripper always uses action")
    ap.add_argument("--gap-warn-deg",type=float,default=2.0,
                    help="warn/reject when |action-state| at t_g exceeds this many degrees")
    ap.add_argument("--gap-strict",action="store_true",
                    help="reject episodes whose action-state gap exceeds --gap-warn-deg")
    ap.add_argument("--bench-dz",type=float,default=0.0,
                    help="raise table, tray and spawn height together (m)")
    ap.add_argument("--scene-variant",choices=tuple(SCENE_VARIANTS),default="baseline",
                    help="baseline=checked-in kit scene; analysis=128x86x44 mm box + 28.5 mm pads")
    args=ap.parse_args(); runtime_check()
    if args.videos < 0 or args.videos > 2: ap.error("--videos must be 0, 1, or 2")
    out=allowed_output(args.out); os.chdir(out)
    if args.scene_variant == "analysis":
        scene_path = write_analysis_scene(PROJECT, out, args.goal)
        os.environ["SCENE"] = str(scene_path)
    else:
        scene_path = PROJECT/"scenes"/scene_for_goal(args.goal)
        os.environ["SCENE"] = scene_for_goal(args.goal)
    episodes,expected,info=load_episodes(args.data,args.episodes)
    env=ReplayEnv(); records=[]
    if args.scene_variant == "analysis":
        source_paths = [PROJECT/"envs/grasp_env.py", scene_path]
        source_paths += sorted((scene_path.parent/"parts").glob("*.xml"))
    else:
        source_paths = [PROJECT/"envs/grasp_env.py", scene_path,
                        PROJECT/"scenes"/scene_for_goal(args.goal, photo=True)]
        if args.goal == "tray":
            source_paths.append(PROJECT/"parts/tray.xml")
    source_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
    payload=dict(data=str(Path(args.data).expanduser().resolve()),fps=30,python=sys.executable,
        mujoco=mj.__version__,expected_episodes=expected,source_hashes=source_hashes,
        arm_source=args.arm_source,gap_warn_deg=args.gap_warn_deg,gap_strict=args.gap_strict,
        bench_dz=args.bench_dz,scene_variant=args.scene_variant,
        scene_file=str(scene_path.relative_to(ROOT)),
        scene_variant_spec=SCENE_VARIANTS[args.scene_variant],results=records,summary={})
    if args.goal == "tray":
        payload["goal"] = "tray"
    try:
        apply_bench_dz(env, args.bench_dz)
        for eid in expected:
            try:
                if eid not in episodes: raise ValueError("Episode missing from parquet")
                r=replay_episode(env,eid,*episodes[eid],out=out,goal_mode=args.goal,
                                 arm_source=args.arm_source,gap_warn_deg=args.gap_warn_deg,
                                 gap_strict=args.gap_strict)
            except Exception as exc:
                r=dict(episode=eid,status="error",picked=False,placed=False,dropped=False,
                       error=f"{type(exc).__name__}: {exc}",traceback=traceback.format_exc())
                r["reason"]=failure_reason(r,args.goal)
            if args.goal == "tray":
                r.setdefault("on_tray_tilted",False)
            records.append(r); payload["summary"]=aggregate(records,goal_geometry(env.m,args.goal))
            write_reports(out,payload)
            print(json.dumps(r,ensure_ascii=False),flush=True)
    finally: env.close()
    if args.videos:
        from view_replay import export_selected
        export_selected(out,args.videos)
    print(json.dumps(payload["summary"],ensure_ascii=False),flush=True)
    if payload["summary"]["errors"]: raise SystemExit(1)


if __name__=="__main__": main()
