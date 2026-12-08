#!/usr/bin/env python3
"""Measure an air-only approach from the guarded OCM leveling endpoint."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_same_view import ExperimentCamera, c5_budget, experiment_calibration


STATIONS_M = (0.080, 0.060, 0.040, 0.030)
STATION_TOL_M = 0.00125
HARD_FLOOR_M = 0.020
MAX_WINDOWS = 48
FAULT_STATION_M = 0.060
MAX_XY_M = 0.005
MAX_TILT_DEG = 3.0
GUARD_PHASE = "air_approach"
CASES = {
    "center_step": ("descent", "hover", "occluded", "side_unavailable"),
    "y_pos": ("descent", "hover", "occluded"),
    "x_neg_step": ("descent",),
    "held_friction_yaw": ("descent",),
}
SOURCE_FILES = (
    "ocm_preinsert_approach.py", "ocm_leveling.py", "ocm_same_view.py",
    "ocm_mujoco.py", "ocm_rgbd.py", "gsh_lab.py", "dtc_crm_mujoco_c4c5.py",
)


def fixture_top_m(plant):
    model = plant.model
    boxes = [
        index for index in range(model.ngeom)
        if model.geom_bodyid[index] == plant.ids["slot_plate"] and model.geom_contype[index]
    ]
    if len(boxes) != 5 or any(
        model.geom_type[index] != plant.mj.mjtGeom.mjGEOM_BOX
        or not np.allclose(model.geom_quat[index], [1, 0, 0, 0])
        for index in boxes
    ):
        raise ValueError("expected five axis-aligned collision boxes in the slot frame")
    return float(max(model.geom_pos[index, 2] + model.geom_size[index, 2] for index in boxes))


def descent_step_m(observed_gap_m, reserve_m, station_m):
    """Select a downward increment with room for observation error and stopping."""
    return min(leveling.MAX_FLANGE_SHIFT_M,
               max(0.0, observed_gap_m - reserve_m - max(station_m, HARD_FLOOR_M)))


def approach_quality(record, rim_m):
    observation, state = record["observation"], record["truth"]
    if not state["grasp_bilateral"] or any(
        state["tray_contacts"].get(name, 0) for name in ("slot_plate", "world")
    ):
        return "CONTACT_OR_GRASP_LOSS"
    issue = ocm.data_quality(observation)
    if issue is not None:
        return issue
    pose = np.asarray(observation["T_S_O"])
    if (not np.all(np.isfinite(pose)) or not np.isfinite(observation["uncertainty_m"])
            or observation["uncertainty_m"] < 0):
        return "INVALID_APPROACH_ESTIMATE"
    if leveling.bottom_z_m(pose) - rim_m - observation["uncertainty_m"] <= HARD_FLOOR_M:
        return "OBSERVED_AIR_FLOOR"
    if (np.linalg.norm(pose[:2, 3]) > MAX_XY_M
            or np.linalg.norm(leveling.tilt_deg(pose[:3, :3])) > MAX_TILT_DEG):
        return "APPROACH_POSE_OUTSIDE_WINDOW"
    return None


def vertical_command(plant, observation, step_m):
    q0 = plant.data.ctrl[:6].copy()
    flange, attitude = plant.kin.fk(q0)
    slot_up = np.asarray(observation["T_B_S"])[:3, 2]
    q, converged = plant.kin.ik(flange - step_m * slot_up, attitude, q0, tol=1e-6)
    if not converged or np.max(np.abs(q - q0)) > leveling.MAX_JOINT_SHIFT_RAD:
        return None
    return q


def approach(plant, camera, arm, hover_windows=None, *, on_station=None, on_physics_step=None):
    prior = leveling.attempt(plant, camera, "backoff")
    rim = fixture_top_m(plant)
    start = prior["records"][-1]
    records, windows, stations = [start], [], []
    minimum_gap = float("inf")

    def check_air_floor():
        nonlocal minimum_gap
        if on_physics_step is not None:
            on_physics_step(plant.data)
        plant.mj.mj_kinematics(plant.model, plant.data)
        truth = ocm.rel_pose(plant.body_pose("slot_plate"), plant.body_pose("dtc_tray"))
        gap = leveling.bottom_z_m(truth) - rim
        minimum_gap = min(minimum_gap, gap)
        return "SIM_AIR_FLOOR" if not np.isfinite(gap) or gap <= HARD_FLOOR_M else None

    original_d = prior["transport"]["c4_levels"]["D"]
    stop = check_air_floor() or approach_quality(start, rim)
    if stop is None and not (original_d and prior["post_level_d"]):
        stop = "START_C4_LEVEL_D_NOT_MET"
    # Record the intervention sample itself so coverage and a bad frame are auditable.
    if arm == "side_unavailable" and stop is None:
        camera.calibration = experiment_calibration("side_unavailable")
        records.append(leveling.sample(plant, camera, "side_camera_unavailable"))
    limit = hover_windows if arm == "hover" else MAX_WINDOWS
    while stop is None:
        record = records[-1]
        stop = approach_quality(record, rim)
        if stop is not None:
            break
        obs = record["observation"]
        stage = None
        descent = 0.0
        q = plant.data.ctrl[:6].copy()
        if arm != "hover":
            if len(stations) == len(STATIONS_M):
                stop = "STATIONS_COMPLETE"
                break
            stage = STATIONS_M[len(stations)]
            gap = leveling.bottom_z_m(np.asarray(obs["T_S_O"])) - rim
            if gap < stage - STATION_TOL_M:
                stop = "STATION_OVERSHOOT"
                break
            if gap <= stage + STATION_TOL_M:
                stations.append({"target_gap_mm": stage * 1000, "record_index": len(records) - 1})
                if on_station is not None and on_station(stage, record):
                    records.append(leveling.sample(plant, camera, "station_reobserve"))
                if arm == "occluded" and stage == FAULT_STATION_M:
                    records.append(leveling.sample(plant, camera, "occlusion_injected", fault="occluded"))
                continue
            descent = descent_step_m(gap, obs["uncertainty_m"], stage)
            if descent <= 0:
                stop = "STATION_RESERVE_LIMIT"
                break
            q = vertical_command(plant, obs, descent)
            if q is None:
                stop = "BOUNDED_IK_REJECTED"
                break
        if len(windows) >= limit:
            stop = "HOVER_COMPLETE" if arm == "hover" else "WINDOW_LIMIT"
            break
        start_t = float(plant.data.time)
        stop = plant.drive(q, plant.scenario.close, leveling.DRIVE_STEPS, GUARD_PHASE,
                           smooth=True, protect=True, guard=check_air_floor)
        windows.append({
            "source": ocm.VISION, "station_m": stage, "requested_down_mm": descent * 1000,
            "joint_targets_rad": q.tolist(), "elapsed_s": float(plant.data.time) - start_t,
            "input_record_index": len(records) - 1,
        })
        records.append(leveling.sample(plant, camera, GUARD_PHASE))

    final = records[-1]
    final_preflight = c5_budget({
        "c4_levels": {"D": original_d and prior["post_level_d"]
                      and final["truth"]["xy_error_mm"] <= ocm.LEVELS_MM["D"]},
        "observations": [final["observation"]],
    })
    return {
        "prior": prior, "records": records, "windows": windows, "stations": stations,
        "terminal": stop, "fixture_top_mm": 1000 * rim, "minimum_physics_gap_mm": 1000 * minimum_gap,
        "final_c5_preflight": final_preflight,
    }


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    scenarios = {case.name: case for case in (*ocm.CONFIRM, *ocm.HELD_OUT)}
    cases = (args.case,) if args.case else tuple(CASES)
    for name in cases:
        scenario = scenarios[name]
        hover_windows = None
        for arm in CASES[name]:
            plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario)
            camera = ExperimentCamera(plant, "same_camera", ocm.CALIBRATION)
            try:
                result = approach(plant, camera, arm, hover_windows)
            finally:
                camera.close()
            if arm == "descent":
                hover_windows = len(result["windows"])
            key = f"{name}-{arm}"
            ocm.as_json(args.out / f"{key}.json", {
                "scenario": asdict(scenario), "arm": arm,
                "physics_sha256": plant.physics_sha, "scene_sha256": plant.scene_sha,
                "base_model_sha256": plant.model_sha, "mesh_sha256": plant.mesh_sha,
                "mapping_sha256": plant.mapping_sha, "result": result,
            })
            print(f"{key}: {result['terminal']}, {len(result['windows'])} windows, "
                  f"minimum {result['minimum_physics_gap_mm']:.3f} mm, "
                  f"C5 {result['final_c5_preflight']['reason']}", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "experiment": "ocm-air-only-approach", "cases": cases,
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                 text=True).strip(),
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in SOURCE_FILES},
        "bounds": {
            "station_targets_mm": [gap * 1000 for gap in STATIONS_M],
            "station_observed_tolerance_mm": STATION_TOL_M * 1000,
            "hard_floor_mm": HARD_FLOOR_M * 1000, "max_windows": MAX_WINDOWS,
            "steps_per_window": leveling.DRIVE_STEPS, "max_xy_mm": MAX_XY_M * 1000,
            "max_tilt_deg": MAX_TILT_DEG, "max_joint_increment_rad": leveling.MAX_JOINT_SHIFT_RAD,
            "max_descent_step_mm": leveling.MAX_FLANGE_SHIFT_M * 1000,
        },
        "channels": {
            "motion": ocm.VISION, "physics_contact_floor_and_scoring": ocm.ORACLE,
            "hardware_access": False, "real_motion_authority": False, "fallback": "none",
        },
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
