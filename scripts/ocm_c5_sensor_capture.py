#!/usr/bin/env python3
"""Freeze actual RGB-D frames without giving the capture path motion authority."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_c5_geometry_budget import CORNERS, collision_boxes, pocket_geometry
from ocm_dual_view import CANDIDATES, NEW_CASE, PRIMARY
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_same_view import ExperimentCamera
from ocm_view_handover import BACKUP


NEW_SCENARIOS = (
    ocm.Scenario("held_sensor_xy", tray_x_mm=0.35, tray_y_mm=-0.35, yaw_deg=-0.25),
    ocm.Scenario("held_sensor_friction", tray_x_mm=-0.35, tray_y_mm=0.35, yaw_deg=0.25, friction=0.28),
)
CASES = ("center_step", "y_pos", NEW_CASE.name, *(case.name for case in NEW_SCENARIOS))


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    scenarios = {case.name: case for case in (*ocm.CONFIRM, NEW_CASE, *NEW_SCENARIOS)}
    scenario = scenarios[args.case]
    plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras={BACKUP: CANDIDATES[BACKUP]})
    camera = ExperimentCamera(plant, "same_camera", ocm.CALIBRATION)
    views = (PRIMARY, BACKUP)
    samples = []
    tray = collision_boxes(plant, "dtc_tray")
    if len(tray) != 5:
        raise ValueError("expected the recorded tray floor and four walls")
    lower, upper, _, _ = pocket_geometry(collision_boxes(plant, "slot_plate"))
    vertices = np.vstack([position + CORNERS * size for position, size in tray.values()])

    def capture(stage, record):
        obs = record["observation"]
        for view in views:
            rgb, depth = camera.render_rgbd(plant.data, view)
            name = f"station-{round(stage * 1000)}-{view}.npz"
            np.savez_compressed(args.out / name, rgb=rgb, depth_m=depth)
            samples.append({
                "file": name, "view": view, "station_mm": 1000 * stage,
                "actual_time_s": record["truth"]["t_s"],
                "T_S_O_truth": record["truth"]["T_S_O_truth"],
                "controller_T_S_O_if_same_view": obs["T_S_O"] if obs["tray_view"] == view else None,
            })

    try:
        route = approach(plant, camera, "descent", on_station=capture)
    finally:
        camera.close()
    ocm.as_json(args.out / "capture.json", {
        "scenario": asdict(scenario),
        "intrinsics": asdict(camera.intrinsics),
        "geometry": {"tray_collision_vertices_m": vertices.tolist(),
                     "slot_lower_m": lower.tolist(), "slot_upper_m": upper.tolist()},
        "frozen_route": {
            "terminal": route["terminal"], "windows": len(route["windows"]),
            "minimum_physics_gap_mm": route["minimum_physics_gap_mm"],
            "c5": route["final_c5_preflight"],
        },
        "samples": samples,
    })
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "ocm-c5-sensor-reserve-capture", "case": scenario.name, "views": views,
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                 text=True).strip(),
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py",
                                       "ocm_c5_geometry_budget.py", "ocm_c5_sensor_capture.py")},
        "physics_sha256": plant.physics_sha, "scene_sha256": plant.scene_sha,
        "base_model_sha256": plant.model_sha, "mesh_sha256": plant.mesh_sha,
        "channels": {
            "motion": "original same-camera air approach", "snapshots_used_for_motion": False,
            "hardware_access": False, "insert_commands": route["final_c5_preflight"]["insert_commands"],
        },
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.iterdir())},
    })
    print(f"{scenario.name}: {route['terminal']}, {len(samples)} frozen frame pairs", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
