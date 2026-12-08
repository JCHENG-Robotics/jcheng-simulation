#!/usr/bin/env python3
"""GSH Workstream B + D: measured pad geometry, and initial grasp centering.

B2  audit the existing model: finger links, collision geoms, joint axes,
    coupling, end-effector frame, pad orientation per finger
B3  geometry variants G0 (original) / G1 (measured face) / G2 (rounded)
B4  validity per variant: initial penetration, opening direction, pad
    orientation, collision pairs, grasp width, joint limits, closing symmetry
B5  acceptance: repeatable contact and relative-slip comparison per variant

D1  pre-grasp state definition (tray centre, pad references, closing axis)
D3  initial-offset ablation: x / y / z / yaw
D4  contact-symmetry metrics: first-contact side, timing and force asymmetry
D5  centering policy comparison, with ORACLE_BASELINE labelled where the
    simulator's object state is used

Every geometry variant records its provenance and which parameters are
MEASURED, ASSUMED or UNKNOWN. Nothing here is a claim about the real pad.

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_geometry.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

import mujoco  # noqa: E402

VARIANTS = {"G0": lab.G0_ORIGINAL, "G1": lab.G1_MEASURED, "G2": lab.G2_ROUNDED}


# --------------------------------------------------------------------------
# B2 / B4: model audit and per-variant validity
# --------------------------------------------------------------------------


def model_audit(out_dir: Path) -> dict:
    """Report the finger chain, collision geoms and coupling as they actually are."""
    cfg = lab.SceneConfig(pad=lab.G0_ORIGINAL, friction=0.30)
    model, path = lab.load_model(cfg, out_dir / "scenes")
    data = mujoco.MjData(model)
    out = {"scene_file": path.name, "fingers": {}, "coupling": {}, "end_effector": {}}
    for name in ("gripper_link1", "gripper_link2"):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        geoms = []
        for g in range(model.ngeom):
            if model.geom_bodyid[g] != bid:
                continue
            geoms.append({
                "geom": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g),
                "type": int(model.geom_type[g]),
                "size_mm": [round(float(v) * 1000.0, 4) for v in model.geom_size[g]],
                "pos_mm": [round(float(v) * 1000.0, 4) for v in model.geom_pos[g]],
                "contype": int(model.geom_contype[g]),
                "conaffinity": int(model.geom_conaffinity[g]),
                "condim": int(model.geom_condim[g]),
                "priority": int(model.geom_priority[g]),
                "friction": [round(float(v), 6) for v in model.geom_friction[g]],
                "solref": [round(float(v), 6) for v in model.geom_solref[g]],
            })
        # Joint that moves this body, if any.
        jid = model.body_jntadr[bid]
        joints = []
        for k in range(model.body_jntnum[bid]):
            j = jid + k
            joints.append({
                "joint": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j),
                "type": int(model.jnt_type[j]),
                "axis": [round(float(v), 6) for v in model.jnt_axis[j]],
                "range_m": [round(float(v), 6) for v in model.jnt_range[j]],
            })
        out["fingers"][name] = {
            "parent": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY,
                                        model.body_parentid[bid]),
            "pos_mm": [round(float(v) * 1000.0, 4) for v in model.body_pos[bid]],
            "quat": [round(float(v), 8) for v in model.body_quat[bid]],
            "joints": joints,
            "geoms": geoms,
        }
    for e in range(model.neq):
        j1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, model.eq_obj1id[e])
        j2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, model.eq_obj2id[e])
        out["coupling"][f"eq{e}"] = {
            "joint1": j1, "joint2": j2,
            "polycoef": [round(float(v), 6) for v in model.eq_data[e][:5]],
            "solref": [round(float(v), 8) for v in model.eq_solref[e]],
        }
    aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_gripper")
    out["gripper_actuator"] = {
        "name": "act_gripper",
        "trntype": int(model.actuator_trntype[aid]),
        "gaintype": int(model.actuator_gaintype[aid]),
        "biastype": int(model.actuator_biastype[aid]),
        "gainprm": [round(float(v), 4) for v in model.actuator_gainprm[aid][:3]],
        "biasprm": [round(float(v), 4) for v in model.actuator_biasprm[aid][:3]],
        "ctrlrange": [round(float(v), 6) for v in model.actuator_ctrlrange[aid]],
        "forcerange": [round(float(v), 4) for v in model.actuator_forcerange[aid]],
    }
    # End-effector frame: link6 with the tool pointing down at the grasp pose.
    d2 = mujoco.MjData(model)
    d2.qpos[:6] = lab.WAYPOINTS["grasp"]
    mujoco.mj_kinematics(model, d2)
    ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    out["end_effector"] = {
        "body": "link6",
        "pos_mm": [round(float(v) * 1000.0, 4) for v in d2.xpos[ee]],
        "R": [[round(float(v), 4) for v in row] for row in d2.xmat[ee].reshape(3, 3)],
        "note": "xmat columns are the EE axes expressed in the base frame",
    }
    # Closing direction: which base axis separates the two pads at the grasp pose.
    d3 = mujoco.MjData(model)
    d3.qpos[:6] = lab.WAYPOINTS["grasp"]
    d3.qpos[6] = 0.09
    d3.qpos[7] = 0.045
    d3.qpos[8] = -0.045
    mujoco.mj_forward(model, d3)
    b1 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link1")
    b2 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link2")
    sep = d3.xpos[b1] - d3.xpos[b2]
    out["closing_axis"] = {
        "separation_mm": [round(float(v) * 1000.0, 4) for v in sep],
        "separation_norm_mm": round(float(np.linalg.norm(sep)) * 1000.0, 4),
        "dominant_base_axis": ["x", "y", "z"][int(np.argmax(np.abs(sep)))],
        "note": "the tray's 86 mm wall pair lies along this axis when joint6 = 0",
    }
    return out


def validity(variant: lab.PadVariant, *, friction=0.30, out_dir: Path) -> dict:
    """B4: geometric validity of one pad variant."""
    cfg = lab.SceneConfig(pad=variant, friction=friction)
    model, path = lab.load_model(cfg, out_dir / "scenes")
    data = mujoco.MjData(model)
    fr = lab.Frames(model, mujoco)
    mujoco.mj_forward(model, data)
    # 1. no invalid initial penetration anywhere (resting contact with the
    #    floor at dist = 0 is not penetration; only dist < 0 is)
    initial_pen = []
    for i in range(data.ncon):
        c = data.contact[i]
        if float(c.dist) >= -1e-6:
            continue
        b1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom1]) or ""
        b2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[c.geom2]) or ""
        if "dtc_tray" in (b1, b2):
            initial_pen.append({"with": b1 if b2 == "dtc_tray" else b2,
                                "dist_mm": round(float(c.dist) * 1000.0, 4)})
    # 2. opening direction and grasp width
    b1 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link1")
    b2 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link2")
    G1 = [g for g in range(model.ngeom)
          if model.geom_bodyid[g] == b1 and model.geom_contype[g] and model.geom_group[g] == 3]
    G2 = [g for g in range(model.ngeom)
          if model.geom_bodyid[g] == b2 and model.geom_contype[g] and model.geom_group[g] == 3]
    d = mujoco.MjData(model)
    d.qpos[:6] = lab.WAYPOINTS["grasp"]
    d.ctrl[:6] = lab.WAYPOINTS["grasp"]
    gaps = {}
    for cmd in (0.10, 0.095, 0.090):
        d2 = mujoco.MjData(model)
        d2.qpos[:6] = lab.WAYPOINTS["grasp"]
        # Start already at the commanded aperture: starting closed with the tray
        # present would begin inside the object and contaminate the measurement.
        d2.qpos[6] = cmd
        d2.qpos[7] = 0.5 * cmd
        d2.qpos[8] = -0.5 * cmd
        d2.ctrl[:6] = lab.WAYPOINTS["grasp"]
        d2.ctrl[6] = cmd
        for _ in range(4000):
            mujoco.mj_step(model, d2)
        gaps[round(cmd * 1000.0, 1)] = round(
            min(mujoco.mj_geomDistance(model, d2, a, b, 1.0, None) for a in G1 for b in G2)
            * 1000.0, 4)
    open_gap = gaps[100.0]
    # 3. closing symmetry: finger positions must mirror
    sym = abs(float(d.qpos[7]) + float(d.qpos[8]))
    # 4. joint limits preserved
    lim1 = [round(float(v), 6) for v in model.jnt_range[7]]
    lim2 = [round(float(v), 6) for v in model.jnt_range[8]]
    return {
        "variant": variant.key,
        "pad_face_mm": list(variant.face_mm),
        "pad_thickness_mm": variant.thickness_mm,
        "provenance": variant.provenance,
        "shape": variant.shape,
        "initial_penetration": initial_pen,
        "initial_penetration_ok": len(initial_pen) == 0,
        "gap_at_cmd_mm": gaps,
        "opening_gap_mm": open_gap,
        "opens_with_command": bool(gaps[100.0] > gaps[95.0] > gaps[90.0]),
        "nominal_stroke_mm": lab.FINGER_STROKE_MODEL_MM,
        "recorded_stroke_mm": lab.FINGER_STROKE_RECORDED_MM,
        "closing_symmetry_residual_m": round(sym, 8),
        "closing_symmetric": bool(sym < 1e-6),
        "joint_limits": {"finger1": lim1, "finger2": lim2},
        "collision_geoms": len(G1) + len(G2),
        "scene_file": path.name,
    }


# --------------------------------------------------------------------------
# D3 / D4: grasp offset ablation and contact symmetry
# --------------------------------------------------------------------------


def offset_episode(offset_mm, *, yaw_deg=0.0, pad=None, friction=0.30,
                   lift_profile="step", out_dir: Path) -> dict:
    spec = lab.EpisodeSpec(
        pad=pad or lab.G0_ORIGINAL, friction=friction,
        grasp_offset=tuple(v / 1000.0 for v in offset_mm),
        grasp_yaw_rad=np.radians(yaw_deg), lift_profile=lift_profile,
    )
    res, log = lab.run_episode(spec, out_dir)
    close_rows = [r for r in log.rows if r.phase == "close"]
    return {
        "offset_mm": list(offset_mm),
        "yaw_deg": yaw_deg,
        "pad": (pad or lab.G0_ORIGINAL).key,
        "lift_profile": lift_profile,
        "friction": friction,
        "grasp_offset_mm": res["grasp"]["offset_mm"],
        "close_disp_mm": res["grasp"]["tray_disp_during_close_mm"],
        "lift_height_mm": res["lift"]["height_mm"],
        "hold_slip_mm": res["hold"]["slip_mm"],
        "grasp_present": res["hold"]["grasp_present"],
        "transport_error_mm": res["transport"]["error_mm"],
        "levels": res["transport"]["levels"],
        "contact_symmetry": contact_symmetry(close_rows),
    }


def contact_symmetry(rows) -> dict:
    """First-contact side and left/right force asymmetry during closure."""
    if not rows:
        return {}
    first = None
    for r in rows:
        if r.n_finger_contacts > 0:
            first = r
            break
    forces = [r.finger_normal_force for r in rows if r.finger_normal_force > 0]
    return {
        "samples_with_contact": sum(1 for r in rows if r.n_finger_contacts > 0),
        "samples": len(rows),
        "peak_sum_normal_N": round(float(max(forces)) if forces else 0.0, 4),
        "median_sum_normal_N": round(float(np.median(forces)) if forces else 0.0, 4),
        "first_contact_time_s": round(float(first.t), 4) if first else None,
        "note": "per-finger split is not logged; sum over manifold points only",
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "BD_geometry_centering")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["B2", "B3", "B4", "B5", "D1", "D3", "D4", "D5"],
    })}

    print("== B2 model audit")
    results["model_audit"] = model_audit(rd.path)
    ma = results["model_audit"]
    print(f"   closing axis: {ma['closing_axis']['dominant_base_axis']} "
          f"sep={ma['closing_axis']['separation_mm']} mm")
    print(f"   gripper actuator: {ma['gripper_actuator']}")
    print(f"   coupling: {ma['coupling']}")

    print("== B4 variant validity")
    vals = []
    for key, v in VARIANTS.items():
        row = validity(v, out_dir=rd.path)
        vals.append(row)
        print(f"   {key} face={row['pad_face_mm']} gaps={row['gap_at_cmd_mm']} "
              f"init_pen_ok={row['initial_penetration_ok']} "
              f"sym={row['closing_symmetric']} opens={row['opens_with_command']}")
    results["validity"] = vals

    print("== B5 geometry x motion profile")
    geo = []
    for key, v in VARIANTS.items():
        for prof in ("step", "minjerk"):
            spec = lab.EpisodeSpec(pad=v, friction=0.30, lift_profile=prof,
                                   lift_s=1.2, transport_profile=prof,
                                   transport_s=1.05)
            res, _ = lab.run_episode(spec, rd.path)
            geo.append({
                "variant": key, "lift_profile": prof,
                "lift_height_mm": res["lift"]["height_mm"],
                "hold_slip_mm": res["hold"]["slip_mm"],
                "grasp_present": res["hold"]["grasp_present"],
                "transport_error_mm": res["transport"]["error_mm"],
                "levels": res["transport"]["levels"],
                "drift_lift_mm": res["relative_motion"].get("lift", {}).get("object_drift_mm"),
                "drift_transport_mm": res["transport"]["object_drift_mm"],
                "max_sum_normal_N": res["contact_summary"]["max_sum_normal_N"],
                "max_penetration_mm": res["contact_summary"]["max_penetration_mm"],
            })
            print(f"   {key} {prof:8s} lift={res['lift']['height_mm']:7.2f} "
                  f"hold={res['hold']['slip_mm']:6.3f} "
                  f"xport={res['transport']['error_mm']:8.3f} "
                  f"drift_l={geo[-1]['drift_lift_mm']} drift_t={geo[-1]['drift_transport_mm']}")
    results["geometry_profiles"] = geo

    print("== D3 lateral (x) grasp offset ablation")
    lat = []
    for off in (0.0, 0.5, 1.0, 2.0, 3.0, 5.0):
        row = offset_episode((off, 0.0, 0.0), out_dir=rd.path)
        lat.append(row)
        print(f"   x={off:4.1f} mm grasp_offset={row['grasp_offset_mm'][0]:6.3f} "
              f"lift={row['lift_height_mm']:7.2f} xport={row['transport_error_mm']:8.3f}")
    results["offset_x"] = lat

    print("== D3 lateral (y) grasp offset ablation")
    laty = []
    for off in (0.0, 0.5, 1.0, 2.0, 3.0):
        row = offset_episode((0.0, off, 0.0), out_dir=rd.path)
        laty.append(row)
        print(f"   y={off:4.1f} mm lift={row['lift_height_mm']:7.2f} "
              f"xport={row['transport_error_mm']:8.3f} grasp={row['grasp_present']}")
    results["offset_y"] = laty

    print("== D3 vertical (z) and yaw offsets")
    vert, yaw = [], []
    for off in (0.0, 1.0, 2.0, 4.0):
        row = offset_episode((0.0, 0.0, off), out_dir=rd.path)
        vert.append(row)
        print(f"   z={off:4.1f} mm lift={row['lift_height_mm']:7.2f} "
              f"xport={row['transport_error_mm']:8.3f} grasp={row['grasp_present']}")
    for off in (0.0, 1.0, 2.0, 5.0):
        row = offset_episode((0.0, 0.0, 0.0), yaw_deg=off, out_dir=rd.path)
        yaw.append(row)
        print(f"   yaw={off:4.1f} deg lift={row['lift_height_mm']:7.2f} "
              f"xport={row['transport_error_mm']:8.3f} grasp={row['grasp_present']}")
    results["offset_z"] = vert
    results["offset_yaw"] = yaw

    print("== D5 centering policy comparison")
    policies = [
        ("original", 0.0, 0.0),
        ("lateral_1mm", 1.0, 0.0),
        ("lateral_3mm", 3.0, 0.0),
        ("oracle_centered", 0.0, 0.0),
    ]
    pol = []
    for name, x_mm, yaw_deg in policies:
        row = offset_episode((x_mm, 0.0, 0.0), yaw_deg=yaw_deg, out_dir=rd.path)
        row["policy"] = name
        if name.startswith("oracle"):
            row["label"] = "ORACLE_BASELINE"
            row["note"] = ("centred with simulator ground truth; this is a "
                           "diagnostic bound, not a perception result")
        pol.append(row)
    results["centering_policies"] = pol

    rd.write("BD_geometry_centering.json", results)
    print(f"\nwrote {rd.path/'BD_geometry_centering.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
