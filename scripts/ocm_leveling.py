#!/usr/bin/env python3
"""Probe and level a held OCM tray above the slot without commanding insertion."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import math
import os
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_same_view import ExperimentCamera, c5_budget


CALIBRATION_CASES = ("center_step", "center_smooth", "y_pos")
HOLDOUT_CASES = ("held_xy_yaw", "held_yaw_smooth", "x_pos_step", "low_friction")
BACKOFF_FOUND_CASES = ("center_step", "y_pos")
BACKOFF_CONFIRM_CASES = ("x_neg_step", "x_pos_smooth", "held_friction_yaw")
BACKOFF_SCALES = (1.0, 0.5, 0.25)
PROBES_DEG = {
    "zero": (0.0, 0.0),
    "x_plus": (0.55, 0.0), "x_minus": (-0.55, 0.0),
    "y_plus": (0.0, 0.55), "y_minus": (0.0, -0.55),
}
LEVEL_TICKS = 6
DRIVE_STEPS = 550
MAX_STEP_DEG = 0.55
MAX_FLANGE_SHIFT_M = 0.0025
MAX_JOINT_SHIFT_RAD = 0.04
MIN_BOTTOM_Z_M = 0.040
TILT_TARGET_DEG = 0.25
XY_TARGET_M = 0.00025
EMPIRICAL_PAD_MM = 0.05
TRAY_HALF_EXTENTS_M = np.array([0.064, 0.043, 0.022])


def tilt_deg(rotation):
    normal = rotation[:, 2]
    return np.degrees([math.atan2(-normal[1], normal[2]), math.atan2(normal[0], normal[2])])


def rotvec(rotation_rad):
    angle = float(np.linalg.norm(rotation_rad))
    if angle == 0:
        return np.eye(3)
    x, y, z = rotation_rad / angle
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * cross + (1 - math.cos(angle)) * (cross @ cross)


def limit(vector, maximum):
    norm = np.linalg.norm(vector)
    return vector if norm <= maximum else vector * (maximum / norm)


def bottom_z_m(slot_to_tray):
    center = slot_to_tray[:3, :3] @ [0, 0, TRAY_HALF_EXTENTS_M[2]] + slot_to_tray[:3, 3]
    return float(center[2] - np.abs(slot_to_tray[2, :3]) @ TRAY_HALF_EXTENTS_M)


def sample(plant, camera, label, *, fault="none"):
    state = plant.sample(label)
    _, observation = ocm.observe(plant, ocm.VISION, camera, fault=fault)
    if observation["valid"] and observation["tray_view"] != observation["slot_view"]:
        raise RuntimeError("leveling requires a common-camera tray and slot observation")
    return {"truth": state, "observation": observation}


def clearance_guard(item):
    state, observation = item["truth"], item["observation"]
    if not state["grasp_bilateral"] or any(
        state["tray_contacts"].get(name, 0) for name in ("slot_plate", "world")
    ):
        return "CONTACT_OR_GRASP_LOSS"
    issue = ocm.data_quality(observation)
    if issue is not None:
        return issue
    if bottom_z_m(np.asarray(observation["T_S_O"])) < MIN_BOTTOM_Z_M:
        return "AIR_CLEARANCE_REQUIRED"
    return None


def command(plant, observation, angular_deg, lateral_m):
    q0 = plant.data.ctrl[:6].copy()
    flange, attitude = plant.kin.fk(q0)
    slot = np.asarray(observation["T_B_S"])
    tray = np.asarray(observation["T_B_O"])
    delta = rotvec(slot[:3, :3] @ np.deg2rad([*angular_deg, 0]))
    target = tray[:3, 3] + delta @ (flange - tray[:3, 3]) + slot[:3, :3] @ [*lateral_m, 0]
    if np.linalg.norm(target - flange) > MAX_FLANGE_SHIFT_M:
        return None
    q, converged = plant.kin.ik(target, delta @ attitude, q0, tol=1e-6)
    if not converged or np.max(np.abs(q - q0)) > MAX_JOINT_SHIFT_RAD:
        return None
    return q


def attempt(plant, camera, policy):
    transport = ocm.transport_episode(plant, "B3", camera, None)
    initial = sample(plant, camera, "leveling_start")
    records = [initial]
    commands = []
    stop = None
    last_error = None
    stalled = 0
    ticks = 1 if policy in PROBES_DEG else LEVEL_TICKS

    for tick in range(ticks):
        current = records[-1]
        stop = clearance_guard(current)
        if stop is not None:
            break
        angular, lateral = np.zeros(2), np.zeros(2)
        observation = current["observation"]
        if policy in {"level", "backoff"}:
            pose = np.asarray(observation["T_S_O"])
            error = tilt_deg(pose[:3, :3])
            tilt = float(np.linalg.norm(error))
            if last_error is not None and tilt > TILT_TARGET_DEG:
                stalled = stalled + 1 if last_error - tilt < 0.03 else 0
            if stalled >= 2:
                stop = "ATTITUDE_RESPONSE_STALLED"
                break
            last_error = tilt
            if tilt > TILT_TARGET_DEG:
                angular = limit(-error, MAX_STEP_DEG)
            if np.linalg.norm(pose[:2, 3]) > XY_TARGET_M:
                lateral = limit(-0.7 * pose[:2, 3], 0.001)
        elif policy != "hold":
            angular = np.asarray(PROBES_DEG[policy])
        moving = bool(np.any(angular) or np.any(lateral))
        scale = 1.0
        q = plant.data.ctrl[:6].copy()
        if moving:
            for scale in BACKOFF_SCALES if policy == "backoff" else (1.0,):
                q = command(plant, observation, scale * angular, scale * lateral)
                if q is not None:
                    break
        if q is None:
            stop = "BOUNDED_IK_REJECTED"
            break
        commands.append({
            "tick": tick, "source": ocm.VISION, "tilt_request_deg": (scale * angular).tolist(),
            "xy_request_m": (scale * lateral).tolist(), "joint_targets_rad": q.tolist(),
            "moving": moving, "request_scale": scale,
        })
        stop = plant.drive(q, plant.scenario.close, DRIVE_STEPS, "leveling", smooth=True, protect=True)
        records.append(sample(plant, camera, "leveling_measured"))
        if stop is not None:
            break

    final = records[-1]
    safe = clearance_guard(final) is None and stop not in {"CONTACT_OR_GRASP_LOSS", "AIR_CLEARANCE_REQUIRED"}
    post_level_d = safe and final["truth"]["xy_error_mm"] <= ocm.LEVELS_MM["D"]
    preflight = c5_budget({
        "c4_levels": {"D": transport["c4_levels"]["D"] and post_level_d},
        "observations": [final["observation"]],
    })
    return {
        "policy": policy, "transport": transport,
        "records": records, "commands": commands, "terminal": stop or "WINDOW_COMPLETE",
        "post_level_d": bool(post_level_d), "c5_preflight": preflight,
    }


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    cases = {case.name: case for case in (*ocm.CONFIRM, *ocm.HELD_OUT)}
    policies = (args.policy,) if args.policy else ("hold", "level")
    for policy in policies:
        scenario = cases[args.case]
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario)
        camera = ExperimentCamera(plant, "same_camera", ocm.CALIBRATION)
        try:
            result = attempt(plant, camera, policy)
        finally:
            camera.close()
        key = f"{args.case}-{policy}"
        ocm.as_json(args.out / f"{key}.json", {
            "run_id": key, "scenario": asdict(scenario), "scene_sha256": plant.scene_sha,
            "base_model_sha256": plant.model_sha, "physics_sha256": plant.physics_sha,
            "mapping_sha256": plant.mapping_sha, "mesh_sha256": plant.mesh_sha,
            "trajectory": plant.trajectory, "result": result,
        })
        initial, final = [r["truth"] for r in (result["records"][0], result["records"][-1])]
        start, end = [np.linalg.norm(tilt_deg(np.asarray(s["T_S_O_truth"])[:3, :3])) for s in (initial, final)]
        print(f"{key}: tilt {start:.4f} -> {end:.4f} deg, "
              f"XY {final['xy_error_mm']:.4f} mm, {result['terminal']}, "
              f"C5 {result['c5_preflight']['reason']}", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "same-camera-leveling", "case": args.case, "policies": policies,
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                  text=True).strip(),
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in ("ocm_leveling.py", "ocm_same_view.py", "ocm_mujoco.py",
                                       "ocm_rgbd.py", "gsh_lab.py", "dtc_crm_mujoco_c4c5.py")},
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "process": {
            "owned_cli": True, "process_id": os.getpid(), "in_process_backend": "MUJOCO",
            "hardware_drivers_loaded": False, "hardware_access": False,
            "production_control": False, "real_motion_authority": False, "fallback": "none",
        },
        "bounds": {
            "ticks": LEVEL_TICKS, "steps_per_tick": DRIVE_STEPS, "max_step_deg": MAX_STEP_DEG,
            "max_joint_shift_rad": MAX_JOINT_SHIFT_RAD, "max_flange_shift_m": MAX_FLANGE_SHIFT_M,
            "minimum_observed_bottom_z_m": MIN_BOTTOM_Z_M,
            "calibration_cases": CALIBRATION_CASES, "holdout_cases": HOLDOUT_CASES,
            "empirical_clearance_pad_mm": EMPIRICAL_PAD_MM, "backoff_scales": BACKOFF_SCALES,
        },
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=(*CALIBRATION_CASES, *HOLDOUT_CASES, *BACKOFF_CONFIRM_CASES), required=True)
    parser.add_argument("--policy", choices=(*PROBES_DEG, "hold", "level", "backoff"))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
