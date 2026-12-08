#!/usr/bin/env python3
"""Evaluate independent RGB-D coverage on the same no-contact OCM stations."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_same_view import ExperimentCamera, c5_budget


PRIMARY = "side_oblique"
ORIGINAL_TOP = "top_oblique"
TARGET = (0.225, 0.0, 0.071)
CANDIDATES = {
    "east_low": ((0.615, -0.035, 0.370), TARGET),
    "east_high": ((0.660, 0.075, 0.530), TARGET),
    "east_south": ((0.600, -0.350, 0.480), TARGET),
    "east_north": ((0.570, 0.360, 0.440), TARGET),
    "south_east": ((0.430, -0.600, 0.400), TARGET),
    "south_east_low": ((0.480, -0.540, 0.310), TARGET),
    "south_east_high": ((0.440, -0.560, 0.530), TARGET),
    "south_east_far": ((0.520, -0.520, 0.460), TARGET),
    "south_west": ((0.010, -0.550, 0.390), TARGET),
    "south_west_low": ((0.030, -0.560, 0.310), TARGET),
}
SCREEN = ("center_step",)
HOLDOUT = ("y_pos", "held_view_xy")
NEW_CASE = ocm.Scenario("held_view_xy", tray_x_mm=0.5, tray_y_mm=-0.5, yaw_deg=0.35)
LARGE_BIAS_M = 0.003
SMALL_BIAS_M = 0.0005


def biased_calibration(views, selected, shift_m):
    shifted = dict(views)
    transform, axes = views[selected]
    transform = transform.copy()
    transform[0, 3] += shift_m
    shifted[selected] = (transform, axes)
    return shifted


def observation(plant, camera, views, truth, *, fault="none"):
    control_views = camera.calibration
    try:
        camera.calibration = views
        _, observed = ocm.observe(plant, ocm.VISION, camera, fault=fault)
    finally:
        camera.calibration = control_views
    issue = ocm.data_quality(observed)
    result = {"issue": issue, "observation": observed, "c5": c5_budget({
        "c4_levels": {"D": truth["xy_error_mm"] <= ocm.LEVELS_MM["D"]},
        "observations": [observed],
    })}
    if issue is not None:
        return result
    if observed["source"] != ocm.VISION or observed["tray_view"] != observed["slot_view"]:
        raise RuntimeError("expected a same-camera RGB-D pair")
    actual = np.asarray(truth["T_S_O_truth"])
    estimate = np.asarray(observed["T_S_O"])
    relative = ocm.rel_pose(actual, estimate)
    fixture_error = np.asarray(observed["T_B_S"])[:3, 3] - plant.body_pose("slot_plate")[:3, 3]
    result.update({
        "relative_error_mm": 1000 * float(np.linalg.norm(relative[:3, 3])),
        "relative_angle_error_deg": ocm.rotation_deg(relative[:3, :3]),
        "fixture_base_error_mm": 1000 * float(np.linalg.norm(fixture_error)),
        "clearance_overstatement_mm": (1000 * (
            ocm.insertion_clearance_m(estimate) - ocm.insertion_clearance_m(actual)
        )).tolist(),
    })
    return result


def inspect_station(plant, camera, extra, backup, stage, record):
    truth = record["truth"]
    original = dict(ocm.CALIBRATION)
    primary = {PRIMARY: original[PRIMARY]}
    top = {ORIGINAL_TOP: original[ORIGINAL_TOP]}
    policies = {"installed_pair": original, "primary_only": primary, "original_top_only": top}
    if backup is None:
        policies.update({name: {name: ocm.calibration(*spec)} for name, spec in extra.items()})
    else:
        alternate = {backup: ocm.calibration(*extra[backup])}
        pair = {**primary, **alternate}
        policies.update({
            "backup_only": alternate, "new_pair": pair,
            "small_backup_bias": biased_calibration(pair, backup, SMALL_BIAS_M),
            "large_backup_bias": biased_calibration(pair, backup, LARGE_BIAS_M),
            "large_bias_backup_only": biased_calibration(alternate, backup, LARGE_BIAS_M),
        })
    readings = {name: observation(plant, camera, views, truth) for name, views in policies.items()}
    if backup is not None:
        readings["both_occluded"] = observation(plant, camera, pair, truth, fault="occluded")
    return {"station_mm": 1000 * stage, "truth": truth, "readings": readings}


def run(args, mujoco):
    cases = SCREEN if args.phase == "screen" else (*SCREEN, *HOLDOUT)
    if args.case is not None:
        if args.case not in cases:
            raise ValueError("case is outside the declared phase")
        cases = (args.case,)
    backup = args.backup
    extra = CANDIDATES if backup is None else {backup: CANDIDATES[backup]}
    scenarios = {scenario.name: scenario for scenario in (*ocm.CONFIRM, NEW_CASE)}
    args.out.mkdir(parents=True, exist_ok=False)
    for name in cases:
        scenario = scenarios[name]
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras=extra)
        camera = ExperimentCamera(plant, "same_camera", ocm.CALIBRATION)
        stations = []

        def inspect(stage, record):
            stations.append(inspect_station(plant, camera, extra, backup, stage, record))

        try:
            route = approach(plant, camera, "descent", on_station=inspect)
        finally:
            camera.close()
        ocm.as_json(args.out / f"{name}.json", {
            "scenario": asdict(scenario), "physics_sha256": plant.physics_sha,
            "scene_sha256": plant.scene_sha, "base_model_sha256": plant.model_sha,
            "mesh_sha256": plant.mesh_sha, "mapping_sha256": plant.mapping_sha,
            "fixture_top_mm": route["fixture_top_mm"],
            "minimum_physics_gap_mm": route["minimum_physics_gap_mm"],
            "trajectory_terminal": route["terminal"], "stations": stations,
            "route_final_c5": route["final_c5_preflight"],
        })
        print(f"{name}: {route['terminal']}, {len(stations)} stations", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "ocm-pre-insertion-dual-optical-coverage", "phase": args.phase,
        "cases": cases, "backup": backup, "camera_fovy_deg": ocm.FOVY,
        "camera_layout": {**ocm.CAMERAS, **extra},
        "faults_injected_only_into_shadow_observations": {
            "small_backup_x_extrinsic_bias_mm": 1000 * SMALL_BIAS_M,
            "large_backup_x_extrinsic_bias_mm": 1000 * LARGE_BIAS_M,
            "both_occluded": "blank both rendered RGB images",
            "single_camera_loss": "omit the lost camera from the observation call",
        },
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py")},
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                text=True).strip(),
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "channels": {
            "actuation_observation": "original side and top only", "scored_observation": ocm.VISION,
            "hardware_access": False, "physical_insertion": False, "fallback_motion": False,
        },
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("screen", "confirm"), required=True)
    parser.add_argument("--backup", choices=CANDIDATES)
    parser.add_argument("--case", choices=(*SCREEN, *HOLDOUT))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (args.phase == "confirm") != (args.backup is not None):
        parser.error("supply --backup only for confirmation")
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
