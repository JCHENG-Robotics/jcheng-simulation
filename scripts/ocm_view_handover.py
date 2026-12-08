#!/usr/bin/env python3
"""Exercise guarded RGB-D handover during the OCM air-only approach."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_dual_view import CANDIDATES, LARGE_BIAS_M, NEW_CASE, PRIMARY, biased_calibration
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_same_view import ExperimentCamera


BACKUP = "south_east_high"
DATUM_STATION_M = 0.080
FAULT_STATION_M = 0.060
DATUM_TRANSLATION_M = 0.001
DATUM_ANGLE_DEG = 0.25
PAIR_TRANSLATION_M = 0.002
WINDOW_S = leveling.DRIVE_STEPS * ocm.PHYSICS_DT
CASES = {
    "center_step": ("clean", "primary_loss", "backup_loss", "transient_primary_loss", "both_loss",
                    "drift_after_handover", "both_visible_bias", "no_datum"),
    "y_pos": ("clean", "primary_loss", "biased_backup", "both_loss"),
    "held_view_xy": ("clean", "primary_loss", "backup_loss"),
}


class FixtureHandover:
    """Authorize a fresh same-camera pose against a frozen paired-view fixture datum."""

    def __init__(self):
        self.anchor = None
        self.active = PRIMARY

    def select(self, poses):
        if not poses:
            return None, "MARKERS_UNAVAILABLE", {}
        if len(poses) == 2 and any(np.linalg.norm(left[:3, 3] - right[:3, 3]) > PAIR_TRANSLATION_M
                                   for left, right in zip(poses[PRIMARY], poses[BACKUP])):
            return None, "VIEW_DISAGREEMENT", {}
        if self.anchor is None:
            if len(poses) != 2:
                return None, "FIXTURE_DATUM_UNAVAILABLE", {}
            anchor = poses[PRIMARY][1]
        else:
            anchor = self.anchor
        residuals = {}
        for view, (_, fixture) in poses.items():
            displacement = float(np.linalg.norm(fixture[:3, 3] - anchor[:3, 3]))
            angle = ocm.rotation_deg(anchor[:3, :3].T @ fixture[:3, :3])
            residuals[view] = {"translation_mm": 1000 * displacement, "angle_deg": angle}
        if any(row["translation_mm"] > 1000 * DATUM_TRANSLATION_M or row["angle_deg"] > DATUM_ANGLE_DEG
               for row in residuals.values()):
            return None, "FIXTURE_DATUM_MISMATCH", residuals
        if self.anchor is None:
            self.anchor = anchor.copy()
        if self.active not in poses:
            self.active = next(iter(poses))
        return self.active, None, residuals


class HandoverCamera(ExperimentCamera):
    """Keep old observation until the first station, then sample calibrated views independently."""

    def __init__(self, plant, arm):
        super().__init__(plant, "same_camera", ocm.CALIBRATION)
        self.arm = arm
        self.enabled = False
        self.fault_at = None
        self.policy = FixtureHandover()
        self.air_views = {PRIMARY: ocm.CALIBRATION[PRIMARY], BACKUP: ocm.calibration(*CANDIDATES[BACKUP])}

    def station(self, height, record):
        if height == DATUM_STATION_M:
            self.enabled = True
            return True
        if height == FAULT_STATION_M:
            # Fire on the first observation made after a full window toward 40 mm.
            self.fault_at = record["truth"]["t_s"] + WINDOW_S / 2
        return False

    def fault_state(self, time):
        if self.arm == "no_datum":
            return (PRIMARY,), False
        if self.fault_at is None or time < self.fault_at:
            return (), False
        elapsed = time - self.fault_at
        if self.arm in {"primary_loss", "biased_backup", "drift_after_handover"}:
            bias = self.arm == "biased_backup" or (
                self.arm == "drift_after_handover" and elapsed >= 2 * WINDOW_S
            )
            return (PRIMARY,), bias
        if self.arm == "transient_primary_loss" and elapsed < 3 * WINDOW_S:
            return (PRIMARY,), False
        if self.arm == "backup_loss":
            return (BACKUP,), False
        if self.arm == "both_loss":
            return (PRIMARY, BACKUP), False
        return (), self.arm == "both_visible_bias"

    def observe(self, state, fault, snapshot=None):
        if not self.enabled:
            return super().observe(state, fault, snapshot)
        if snapshot is not None:
            raise ValueError("handover control logs per-view estimates in the episode results")
        dropped, biased = self.fault_state(float(state.time))
        calibrations = self.air_views
        if biased:
            calibrations = biased_calibration(calibrations, BACKUP, LARGE_BIAS_M)
        estimates, metadata, issues = {}, {}, {}
        for view, calibration in calibrations.items():
            if view in dropped:
                issues[view] = "CAMERA_UNAVAILABLE"
                continue
            poses, meta = ocm.Camera.observe(self, state, fault, require_common_view=True,
                                             calibration={view: calibration})
            issue = ocm.data_quality({**meta, "age_s": 0.0})
            if issue is not None:
                issues[view] = issue
                continue
            estimates[view], metadata[view] = poses, meta
        selected, stop, residuals = self.policy.select(estimates)
        trace = {
            "handover_active": True, "unavailable_views": list(dropped),
            "model_injected_backup_shift_mm": 1000 * LARGE_BIAS_M if biased else 0.0,
            "view_issues": issues, "usable_views": list(estimates),
            "fixture_datum_residuals": residuals,
            "datum_latched": self.policy.anchor is not None,
        }
        if stop is not None:
            return None, {"valid": False, "reason": stop, **trace}
        return estimates[selected], {**metadata[selected], **trace}


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    cases = {case.name: case for case in (*ocm.CONFIRM, NEW_CASE)}
    scenario = cases[args.case]
    arms = (args.arm,) if args.arm is not None else CASES[args.case]
    for arm in arms:
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras={BACKUP: CANDIDATES[BACKUP]})
        camera = HandoverCamera(plant, arm)
        try:
            result = approach(plant, camera, "descent", on_station=camera.station)
        finally:
            camera.close()
        ocm.as_json(args.out / f"{arm}.json", {
            "arm": arm, "scenario": asdict(scenario), "physics_sha256": plant.physics_sha,
            "scene_sha256": plant.scene_sha, "base_model_sha256": plant.model_sha,
            "mesh_sha256": plant.mesh_sha, "mapping_sha256": plant.mapping_sha, "result": result,
        })
        c5_reason = result["final_c5_preflight"]["reason"]
        print(f"{args.case}/{arm}: {result['terminal']}, {len(result['windows'])} windows, "
              f"minimum {result['minimum_physics_gap_mm']:.3f} mm, {c5_reason}", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "ocm-guarded-optical-handover", "case": args.case, "arms": arms,
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                text=True).strip(),
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py")},
        "bounds": {
            "datum_station_mm": 1000 * DATUM_STATION_M, "fault_after_station_mm": 1000 * FAULT_STATION_M,
            "datum_translation_mm": 1000 * DATUM_TRANSLATION_M, "datum_angle_deg": DATUM_ANGLE_DEG,
            "pair_translation_mm": 1000 * PAIR_TRANSLATION_M, "window_s": WINDOW_S,
        },
        "channels": {"motion": ocm.VISION, "fixture_anchor": "paired_fixed_rgbd", "hardware_access": False,
                     "physics_contact_and_air_guard": ocm.ORACLE, "insertion_path": False},
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--arm")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.arm is not None and args.arm not in CASES[args.case]:
        parser.error("arm is outside the case's declared campaign")
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
