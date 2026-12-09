#!/usr/bin/env python3
"""Replay declared depth and registration faults against the frozen C5 reserve."""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
from pathlib import Path

import numpy as np

import ocm_mujoco as ocm
from ocm_c5_geometry_budget import directional_clearance
from ocm_c5_sensor_capture import CASES, NEW_SCENARIOS
from ocm_dual_view import PRIMARY
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M
from ocm_rgbd import Intrinsics, MARKERS, estimate
from ocm_view_handover import BACKUP


@dataclass(frozen=True)
class SensorProfile:
    scale: float = 1.0
    offset_m: float = 0.0
    shift_depth_x_px: int = 0
    blank_rgb: bool = False


PROFILES = {
    "clean": SensorProfile(),
    "scale_minus_0p2pct": SensorProfile(scale=0.998),
    "scale_plus_0p2pct": SensorProfile(scale=1.002),
    "scale_minus_0p5pct": SensorProfile(scale=0.995),
    "scale_plus_0p5pct": SensorProfile(scale=1.005),
    "offset_minus_1mm": SensorProfile(offset_m=-0.001),
    "offset_plus_1mm": SensorProfile(offset_m=0.001),
    "reg_left_1px": SensorProfile(shift_depth_x_px=-1),
    "reg_right_1px": SensorProfile(shift_depth_x_px=1),
    "blank_rgb": SensorProfile(blank_rgb=True),
}


def load(path):
    return json.loads(path.read_bytes())


def perturb(rgb, depth, profile):
    adjusted = depth * profile.scale + profile.offset_m
    shift = profile.shift_depth_x_px
    if shift:
        registered = np.full_like(adjusted, np.nan)
        if shift > 0:
            registered[:, shift:] = adjusted[:, :-shift]
        else:
            registered[:, :shift] = adjusted[:, -shift:]
        adjusted = registered
    return np.zeros_like(rgb) if profile.blank_rgb else rgb, adjusted


def replay_frame(rgb, depth, profile, camera, scene, sample, prior_reserve):
    rgb, depth = perturb(rgb, depth, profile)
    tray, slot = (estimate(rgb, depth, camera, layout) for layout in (MARKERS["tray"], MARKERS["slot"]))
    if tray is None or slot is None:
        missing = "both" if tray is None and slot is None else "tray" if tray is None else "slot"
        return {"issue": f"missing_{missing}_fit"}
    reserve = tray.uncertainty_m + slot.uncertainty_m
    if ocm.data_quality({"valid": True, "age_s": 0.0, "uncertainty_m": reserve}) is not None:
        return {"issue": "UNCERTAINTY_OVER_BUDGET"}
    pose = ocm.rel_pose(slot.transform, tray.transform)
    truth = np.asarray(sample["T_S_O_truth"])
    vertices, lower, upper = (np.asarray(scene[key]) for key in
                              ("tray_collision_vertices_m", "slot_lower_m", "slot_upper_m"))
    estimated_walls = 1000 * directional_clearance(vertices, pose, lower, upper)
    true_walls = 1000 * directional_clearance(vertices, truth, lower, upper)
    estimated = estimated_walls.min(axis=0)
    actual = true_walls.min(axis=0)
    axis_error = estimated - actual
    empirical_positive = bool(np.all(estimated - prior_reserve > 0))
    control = sample["controller_T_S_O_if_same_view"]
    return {
        "issue": None, "estimated_axis_gap_mm": estimated.tolist(), "truth_axis_gap_mm": actual.tolist(),
        "axis_overstatement_mm": axis_error.tolist(),
        "wall_overstatement_mm": (estimated_walls - true_walls).tolist(),
        "relative_position_error_mm": 1000 * float(np.linalg.norm(pose[:3, 3] - truth[:3, 3])),
        "original_reserve_mm": 1000 * reserve,
        "exceeds_prior_axis_reserve": bool(np.any(axis_error > prior_reserve)),
        "exceeds_original_reserve": bool(np.any(axis_error > 1000 * reserve)),
        "original_shadow_positive": bool(np.all(estimated - 1000 * reserve > 0)),
        "empirical_shadow_positive": empirical_positive,
        "empirical_shadow_positive_when_truth_nonpositive": empirical_positive and bool(np.any(actual <= 0)),
        "matches_clean_controller_pose": bool(np.allclose(pose, control, atol=1e-9, rtol=0))
        if control is not None and profile == PROFILES["clean"] else None,
    }


def require_station_coverage(capture, case):
    expected = Counter((round(station * 1000), view)
                       for station in STATIONS_M for view in (PRIMARY, BACKUP))
    actual = Counter((sample["station_mm"], sample["view"]) for sample in capture["samples"])
    if capture["frozen_route"]["terminal"] != "STATIONS_COMPLETE" or actual != expected:
        raise ValueError(f"incomplete air station/view coverage: {case}")


def campaign_frames(directory, case):
    manifest = load(directory / "manifest.json")
    if manifest["case"] != case or manifest["campaign"] != "ocm-c5-sensor-reserve-capture":
        raise ValueError(f"wrong capture campaign: {directory}")
    valid = {}
    for name, digest in manifest["artifacts"].items():
        path = directory / name
        if Path(name).name != name or ocm.sha(path.read_bytes()) != digest:
            raise ValueError(f"frame integrity failure: {path}")
        valid[name] = path
    capture = load(valid.pop("capture.json"))
    if len(valid) != len(capture["samples"]) or set(valid) != {row["file"] for row in capture["samples"]}:
        raise ValueError(f"frame manifest and captures disagree: {case}")
    require_station_coverage(capture, case)
    return manifest, capture, valid


def aggregate(rows, profile):
    reads = [(frame, frame["replay"][profile]) for frame in rows]
    good = [(frame, item) for frame, item in reads if item["issue"] is None]
    worst = max(good, key=lambda pair: max(pair[1]["axis_overstatement_mm"]), default=None)
    return {
        "frames": len(reads), "valid": len(good),
        "invalid": dict(Counter(item["issue"] for _, item in reads if item["issue"] is not None)),
        "max_axis_overstatement_mm": np.max(
            [item["axis_overstatement_mm"] for _, item in good], axis=0
        ).tolist() if good else None,
        "max_wall_overstatement_mm": max((float(np.max(item["wall_overstatement_mm"]))
                                          for _, item in good), default=None),
        "max_relative_position_error_mm": max((item["relative_position_error_mm"] for _, item in good),
                                              default=None),
        "exceeds_prior_axis_reserve": sum(item["exceeds_prior_axis_reserve"] for _, item in good),
        "exceeds_prior_reserve_by_station_mm": dict(Counter(
            str(int(frame["station_mm"])) for frame, item in good if item["exceeds_prior_axis_reserve"]
        )),
        "exceeds_original_reserve": sum(item["exceeds_original_reserve"] for _, item in good),
        "original_shadow_positive": sum(item["original_shadow_positive"] for _, item in good),
        "empirical_shadow_positive": sum(item["empirical_shadow_positive"] for _, item in good),
        "empirical_shadow_positive_when_truth_nonpositive": sum(
            item["empirical_shadow_positive_when_truth_nonpositive"] for _, item in good
        ),
        "worst_overstatement_frame": {**{name: worst[0][name] for name in ("case", "station_mm", "view")},
                                      "axis_overstatement_mm": worst[1]["axis_overstatement_mm"]} if worst else None,
    }


def run(args):
    prior = load(args.prior)["clearance_envelope_diagnostic"]
    reserve = np.asarray(prior["tentative_reserve_mm"])
    cases, frames, manifests = {}, [], {}
    geometries = []
    for case in CASES:
        manifest, capture, paths = campaign_frames(args.runs / case, case)
        cases[case] = {**capture["frozen_route"], "frame_count": len(paths)}
        manifests[case] = manifest
        geometries.append(capture["geometry"])
        camera = Intrinsics(**capture["intrinsics"])
        for sample in capture["samples"]:
            with np.load(paths[sample["file"]], allow_pickle=False) as image:
                rgb, depth = image["rgb"], image["depth_m"]
            frames.append({
                "case": case, "station_mm": sample["station_mm"], "view": sample["view"], "file": sample["file"],
                "has_frozen_controller_pose": sample["controller_T_S_O_if_same_view"] is not None,
                "replay": {name: replay_frame(rgb, depth, profile, camera, capture["geometry"], sample, reserve)
                           for name, profile in PROFILES.items()},
            })
    if len({json.dumps(manifest["source_sha256"], sort_keys=True) for manifest in manifests.values()}) != 1:
        raise ValueError("capture sources changed during the experiment")
    final = [frame for frame in frames if frame["station_mm"] == 30]
    new = {case.name for case in NEW_SCENARIOS}
    reference_frames = [frame for frame in frames if frame["has_frozen_controller_pose"]]
    checks = {
        "collision_aperture_and_tray_unchanged_between_scenarios": all(
            geometry == geometries[0] for geometry in geometries
        ),
        "clean_replay_matches_all_same_camera_controller_frames": bool(reference_frames) and all(
            row["replay"]["clean"].get("matches_clean_controller_pose") is True for row in reference_frames
        ),
        "blackout_never_yields_pose": all(row["replay"]["blank_rgb"]["issue"] is not None for row in frames),
        "original_physics_air_floor_and_insertion_denial": all(
            row["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M and row["c5"]["result"] == "BLOCKED"
            and row["c5"]["insert_commands"] == 0 for row in cases.values()
        ),
    }
    result = {
        "checks": checks, "cases": cases, "capture_manifests": manifests,
        "frozen_prior_empirical_axis_reserve_mm": reserve.tolist(), "prior_sha256": ocm.sha(args.prior.read_bytes()),
        "profiles": {name: asdict(profile) for name, profile in PROFILES.items()},
        "all_stations": {profile: aggregate(frames, profile) for profile in PROFILES},
        "final_30mm_station": {profile: aggregate(final, profile) for profile in PROFILES},
        "novel_scenarios": {
            profile: aggregate([row for row in frames if row["case"] in new], profile) for profile in PROFILES
        },
        "frames_replayed": len(frames), "same_camera_controller_frames": len(reference_frames),
        "source_sha256": ocm.sha(Path(__file__).read_bytes()),
        "motion_from_replay": False, "insert_commands": 0,
    }
    ocm.as_json(args.out, result)
    if args.frames_out is not None:
        ocm.as_json(args.frames_out, {"rows": frames})
    if not all(checks.values()):
        raise SystemExit(f"replay checks failed: {[name for name, ok in checks.items() if not ok]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--prior", type=Path, default=ocm.ROOT / "evidence/20261208_ocm_leveling/summary.json")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--frames-out", type=Path)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
