#!/usr/bin/env python3
"""Pair same-camera and independent-camera OCM observations in a bounded C4 trial."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import math
import os
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm


POLICIES = ("independent", "same_camera")
FAULTS = ("clean", "top_shift", "top_yaw", "side_unavailable")
SCENARIOS = ("center_smooth", "low_friction", "held_xy_yaw", "held_yaw_smooth")
DIFFERENTIAL_TRANSLATION_RESERVE_M = 0.0005


def experiment_calibration(fault):
    views = dict(ocm.CALIBRATION)
    if fault == "side_unavailable":
        del views["side_oblique"]
    elif fault in {"top_shift", "top_yaw"}:
        transform, axes = views["top_oblique"]
        transform = transform.copy()
        if fault == "top_shift":
            transform[0, 3] += DIFFERENTIAL_TRANSLATION_RESERVE_M
        else:
            theta = math.radians(0.25)
            c, s = math.cos(theta), math.sin(theta)
            transform[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ transform[:3, :3]
        views["top_oblique"] = (transform, axes)
    return views


class ExperimentCamera(ocm.Camera):
    def __init__(self, plant, policy, calibration):
        super().__init__(plant)
        self.require_common = policy == "same_camera"
        self.calibration = calibration

    def observe(self, state, fault, snapshot=None):
        return super().observe(state, fault, snapshot,
                               require_common_view=self.require_common, calibration=self.calibration)


def c5_budget(transport):
    """Inspect the existing C5 gate and one declared differential translation reserve."""
    result = ocm.insertion_preflight(transport)
    final_observation = transport["observations"][-1]
    if ocm.data_quality(final_observation) is not None:
        return result
    clearance = ocm.insertion_clearance_m(np.asarray(final_observation["T_S_O"]))
    mixed = final_observation["tray_view"] != final_observation["slot_view"]
    reserve = DIFFERENTIAL_TRANSLATION_RESERVE_M if mixed else 0.0
    remaining = clearance - final_observation["uncertainty_m"] - reserve
    return {
        **result,
        "nominal_axis_clearances_mm": (1000 * clearance).tolist(),
        "observation_reserve_mm": 1000 * final_observation["uncertainty_m"],
        "assumed_differential_translation_reserve_mm": 1000 * reserve,
        "remaining_axis_clearances_with_reserves_mm": (1000 * remaining).tolist(),
        "positive_margin_with_reserves": bool(np.all(remaining > 0)),
    }


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    selected = {case.name: case for case in (*ocm.CONFIRM, *ocm.HELD_OUT)}
    calibration = experiment_calibration(args.fault)
    cases = (args.case,) if args.case else SCENARIOS
    for name in cases:
        scenario = selected[name]
        for policy in POLICIES:
            plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario)
            camera = ExperimentCamera(plant, policy, calibration)
            try:
                result = ocm.transport_episode(plant, "B3", camera, None)
            finally:
                camera.close()
            if policy == "same_camera":
                observations = result["observations"]
                if any(row["valid"] and row["tray_view"] != row["slot_view"] for row in observations):
                    raise RuntimeError("same-camera policy returned a mixed-camera pose")
            result["c5_preflight"] = c5_budget(result)
            key = f"{name}-{policy}"
            ocm.as_json(args.out / f"{key}.json", {
                "run_id": key,
                "policy": policy,
                "scenario": asdict(scenario),
                "scene_sha256": plant.scene_sha,
                "base_model_sha256": plant.model_sha,
                "physics_sha256": plant.physics_sha,
                "mapping_sha256": plant.mapping_sha,
                "mesh_sha256": plant.mesh_sha,
                "trajectory": plant.trajectory,
                "result": result,
            })
            print(f"{args.fault} {key}: {result['final']['xy_error_mm']:.5f} mm, "
                  f"C5 {result['c5_preflight']['reason']}", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": f"same-camera-{args.fault}",
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                  text=True).strip(),
        "source_sha256": {
            name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
            for name in ("ocm_same_view.py", "ocm_mujoco.py", "ocm_rgbd.py",
                         "gsh_lab.py", "dtc_crm_mujoco_c4c5.py")
        },
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "process": {
            "owned_cli": True, "process_id": os.getpid(), "in_process_backend": "MUJOCO",
            "hardware_drivers_loaded": False, "hardware_access": False,
            "production_control": False, "real_motion_authority": False, "fallback": "none",
        },
        "policies": POLICIES,
        "cases": cases,
        "fault": args.fault,
        "calibration": {name: transform.tolist() for name, (transform, _) in calibration.items()},
        "assumed_differential_translation_reserve_m": DIFFERENTIAL_TRANSLATION_RESERVE_M,
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fault", choices=FAULTS, required=True)
    parser.add_argument("--case", choices=("center_step", *SCENARIOS),
                        help="run a single case, including the prior Level D positive control")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
