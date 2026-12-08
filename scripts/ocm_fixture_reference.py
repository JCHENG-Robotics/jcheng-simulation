#!/usr/bin/env python3
"""Verify an independent fixture-only optical datum against shared control-camera bias."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_dual_view import CANDIDATES, LARGE_BIAS_M, NEW_CASE, ORIGINAL_TOP, SMALL_BIAS_M
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_same_view import ExperimentCamera
from ocm_view_handover import (
    BACKUP, DATUM_ANGLE_DEG, DATUM_TRANSLATION_M, FixtureHandover, HandoverCamera,
)


TARGET = (0.190, 0.0, 0.025)
WITNESSES = {
    "north_low": ((0.245, 0.630, 0.155), TARGET),
    "north_east_low": ((0.580, 0.450, 0.170), TARGET),
    "east_low": ((0.625, 0.130, 0.170), TARGET),
    "south_low": ((0.260, -0.620, 0.170), TARGET),
    "east_mid": ((0.650, 0.170, 0.340), TARGET),
}
CASES = {
    "center_step": ("clean", "shared_legacy", "shared_guarded", "all_biased", "small_shared", "witness_loss"),
    "y_pos": ("clean", "shared_guarded", "primary_loss"),
    "held_view_xy": ("clean", "shared_legacy", "shared_guarded"),
}


def base_pose_error(reference, estimated):
    displacement = float(np.linalg.norm(estimated[:3, 3] - reference[:3, 3]))
    angle = ocm.rotation_deg(reference[:3, :3].T @ estimated[:3, :3])
    return {"translation_mm": 1000 * displacement, "rotation_deg": angle}


def witness_pose(camera, state, view, transform):
    rgb, depth = camera.render_rgbd(state, view)
    fit = ocm.estimate(rgb, depth, camera.intrinsics, ocm.MARKERS["slot"])
    if fit is None or fit.uncertainty_m > 0.002:
        return None, {"valid": False, "view": view, "reason": "FIXTURE_MARKERS_UNAVAILABLE"}
    estimate = transform @ fit.transform
    return estimate, {"valid": True, "view": view, "T_B_S_witness": estimate.tolist(),
                      "fit_uncertainty_mm": 1000 * fit.uncertainty_m,
                      "fit_residual_mm": 1000 * fit.residual_m, "pixel_counts": fit.pixel_counts}


def shifted_extrinsic(transform, shift_m):
    result = transform.copy()
    result[0, 3] += shift_m
    return result


class WitnessHandover(FixtureHandover):
    def __init__(self):
        super().__init__()
        self.reference = None
        self.reference_residuals = {}

    def select(self, poses):
        self.reference_residuals = {}
        if self.reference is None:
            return None, "INDEPENDENT_FIXTURE_REFERENCE_UNAVAILABLE", {}
        self.reference_residuals = {
            view: base_pose_error(self.reference, fixture) for view, (_, fixture) in poses.items()
        }
        if any(row["translation_mm"] > 1000 * DATUM_TRANSLATION_M or row["rotation_deg"] > DATUM_ANGLE_DEG
               for row in self.reference_residuals.values()):
            return None, "INDEPENDENT_FIXTURE_REFERENCE_MISMATCH", {}
        return super().select(poses)


class ReferenceCamera(HandoverCamera):
    def __init__(self, plant, arm, view, cameras):
        super().__init__(plant, "primary_loss" if arm == "primary_loss" else "clean")
        self.profile = arm
        self.view = view
        self.witness_transform = ocm.calibration(*cameras[view])[0]
        self.control_shift = (SMALL_BIAS_M if arm == "small_shared" else LARGE_BIAS_M
                              if arm in {"shared_legacy", "shared_guarded", "all_biased"} else 0.0)
        self.witness_shift = LARGE_BIAS_M if arm == "all_biased" else 0.0
        if arm != "shared_legacy":
            self.policy = WitnessHandover()
        self.air_views = {
            name: (shifted_extrinsic(transform, self.control_shift), axes)
            for name, (transform, axes) in self.air_views.items()
        }

    def observe(self, state, fault, snapshot=None):
        if not self.enabled:
            return super().observe(state, fault, snapshot)
        lost = self.profile == "witness_loss" and self.fault_at is not None and state.time >= self.fault_at
        reference = None
        if lost:
            audit = {"valid": False, "view": self.view, "reason": "WITNESS_CAMERA_UNAVAILABLE"}
        else:
            reference, audit = witness_pose(self, state, self.view,
                                            shifted_extrinsic(self.witness_transform, self.witness_shift))
        enforced = isinstance(self.policy, WitnessHandover)
        if enforced:
            self.policy.reference = reference
        poses, meta = super().observe(state, fault, snapshot)
        if enforced:
            comparisons = self.policy.reference_residuals
        elif reference is not None and poses is not None:
            comparisons = {meta["slot_view"]: base_pose_error(reference, poses[1])}
        else:
            comparisons = {}
        return poses, {
            **meta, "independent_witness": audit, "witness_gate_enforced": enforced,
            "witness_residuals": comparisons,
            "injected_control_x_shift_mm": 1000 * self.control_shift,
            "injected_witness_x_shift_mm": 1000 * self.witness_shift,
        }


def screen(plant, camera, layouts):
    observations = []

    def capture(height, record):
        truth = plant.body_pose("slot_plate")
        views = {}
        for name, spec in layouts.items():
            estimate, audit = witness_pose(camera, plant.data, name, ocm.calibration(*spec)[0])
            if estimate is not None:
                audit["fixture_truth_error"] = base_pose_error(truth, estimate)
            views[name] = audit
        observations.append({"station_mm": 1000 * height, "time_s": record["truth"]["t_s"], "views": views})

    route = approach(plant, camera, "descent", on_station=capture)
    return {
        "physics_sha256": plant.physics_sha, "scene_sha256": plant.scene_sha,
        "stations": observations, "terminal": route["terminal"], "c5": route["final_c5_preflight"],
    }


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    scenarios = {case.name: case for case in (*ocm.CONFIRM, NEW_CASE)}
    scenario = scenarios[args.case]
    if args.phase == "screen":
        layouts = {ORIGINAL_TOP: ocm.CAMERAS[ORIGINAL_TOP], **WITNESSES}
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras=WITNESSES)
        camera = ExperimentCamera(plant, "same_camera", ocm.CALIBRATION)
        try:
            evidence = screen(plant, camera, layouts)
        finally:
            camera.close()
        ocm.as_json(args.out / "screen.json", evidence)
        print(f"fixture witness screen: {len(evidence['stations'])} stations", flush=True)
    else:
        layout = WITNESSES.get(args.witness, ocm.CAMERAS.get(args.witness))
        extra = {BACKUP: CANDIDATES[BACKUP]}
        if args.witness not in ocm.CAMERAS:
            extra[args.witness] = layout
        for arm in CASES[args.case]:
            plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras=extra)
            camera = ReferenceCamera(plant, arm, args.witness, {args.witness: layout})
            try:
                result = approach(plant, camera, "descent", on_station=camera.station)
            finally:
                camera.close()
            ocm.as_json(args.out / f"{arm}.json", {
                "arm": arm, "scenario": asdict(scenario), "physics_sha256": plant.physics_sha,
                "scene_sha256": plant.scene_sha, "base_model_sha256": plant.model_sha,
                "mesh_sha256": plant.mesh_sha, "mapping_sha256": plant.mapping_sha, "result": result,
            })
            print(f"{args.case}/{arm}: {result['terminal']}, {len(result['windows'])} windows, "
                  f"min {result['minimum_physics_gap_mm']:.3f} mm", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "ocm-independent-fixture-reference", "phase": args.phase, "case": args.case,
        "witness": args.witness, "witness_layout": {ORIGINAL_TOP: ocm.CAMERAS[ORIGINAL_TOP], **WITNESSES},
        "limits": {"translation_mm": 1000 * DATUM_TRANSLATION_M, "angle_deg": DATUM_ANGLE_DEG},
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                 text=True).strip(),
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py",
                                       "ocm_fixture_reference.py")},
        "channels": {"motion": ocm.VISION, "fixture_witness": ocm.VISION,
                     "physics_guard_and_scoring": ocm.ORACLE, "insertion_path": False, "hardware_access": False},
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--phase", choices=("screen", "confirm"), required=True)
    parser.add_argument("--case", choices=CASES, default="center_step")
    parser.add_argument("--witness", choices=(ORIGINAL_TOP, *WITNESSES))
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.phase == "screen" and (args.case != "center_step" or args.witness):
        parser.error("screening uses only the nominal development case")
    if args.phase == "confirm" and not args.witness:
        parser.error("confirmation requires the frozen witness selection")
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
