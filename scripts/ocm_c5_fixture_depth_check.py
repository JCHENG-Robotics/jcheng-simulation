#!/usr/bin/env python3
"""Compare frozen air-approach RGB-D against a separately rendered static fixture."""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
from pathlib import Path

import numpy as np

import ocm_mujoco as ocm
from ocm_c5_sensor_budget import CASES, PROFILES, SensorProfile, campaign_frames, load, perturb, replay_frame
from ocm_dual_view import CANDIDATES, PRIMARY
from ocm_preinsert_approach import HARD_FLOOR_M, SOURCE_FILES, STATIONS_M
from ocm_rgbd import Intrinsics, MARKERS
from ocm_view_handover import BACKUP


CAMPAIGN = "ocm-c5-static-fixture-depth-reference"
REFERENCE_CASE = "center_step"
VIEWS = (PRIMARY, BACKUP)
MIN_PIXELS = 16
MIN_COVERAGE = 0.60
PERCENTILE = 90
LIMIT_MM = 0.20
POLICY = {
    "absolute_depth_percentile": PERCENTILE,
    "max_marker_depth_residual_mm": LIMIT_MM,
    "min_support_fraction": MIN_COVERAGE,
    "min_support_pixels_per_marker": MIN_PIXELS,
}
CHALLENGES = {
    **PROFILES,
    "offset_minus_0p10mm": SensorProfile(offset_m=-0.00010),
    "offset_plus_0p10mm": SensorProfile(offset_m=0.00010),
    "offset_plus_0p30mm": SensorProfile(offset_m=0.00030),
}
SCENE_SOURCES = (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py")


def usable_depth(depth):
    return np.isfinite(depth) & (depth > 0.10) & (depth < 1.25)


def has_color(rgb, color):
    return np.all(np.where(color, rgb > 125, rgb < 65), axis=-1)


def reference_patches(rgb, depth, camera):
    shape = (camera.height, camera.width)
    if rgb.shape != (*shape, 3) or depth.shape != shape:
        raise ValueError("fixture reference is not on the declared image grid")
    patches = []
    for color, _ in MARKERS["slot"]:
        mask = has_color(rgb, color)
        interior = (mask[1:-1, 1:-1] & mask[:-2, 1:-1] & mask[2:, 1:-1]
                    & mask[1:-1, :-2] & mask[1:-1, 2:])
        rows, cols = np.nonzero(interior & usable_depth(depth[1:-1, 1:-1]))
        if not MIN_PIXELS <= len(rows) <= 2800 or np.ptp(rows) > 48 or np.ptp(cols) > 48:
            raise ValueError(f"fixture marker reference is incomplete or ambiguous: {color}")
        rows, cols = rows + 1, cols + 1
        patches.append((color, rows, cols, depth[rows, cols]))
    return patches


def check_frame(rgb, depth, camera, patches):
    shape = (camera.height, camera.width)
    if rgb.shape != (*shape, 3) or depth.shape != shape:
        raise ValueError("challenge is not on the reference image grid")
    markers = []
    for color, rows, cols, reference_depth in patches:
        current = depth[rows, cols]
        support = has_color(rgb[rows, cols], color) & usable_depth(current)
        count = int(np.count_nonzero(support))
        enough = count >= MIN_PIXELS and count >= MIN_COVERAGE * len(reference_depth)
        residual = 1000 * float(np.percentile(np.abs(
            current[support].astype(np.float64) - reference_depth[support]
        ), PERCENTILE)) if enough else None
        markers.append({"rgb": color, "support_pixels": count, "reference_pixels": len(reference_depth),
                        "absolute_depth_p90_mm": residual})
    residuals = [marker["absolute_depth_p90_mm"] for marker in markers]
    if None in residuals:
        return {"outcome": "FIXTURE_SUPPORT_MISSING", "max_marker_p90_mm": None, "markers": markers}
    maximum = max(residuals)
    return {"outcome": "DEPTH_MISMATCH" if maximum > LIMIT_MM else "PASS",
            "max_marker_p90_mm": maximum, "markers": markers}


def capture(out, mujoco):
    scenario = next(case for case in ocm.CONFIRM if case.name == REFERENCE_CASE)
    plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras={BACKUP: CANDIDATES[BACKUP]})
    camera = ocm.Camera(plant)
    out.mkdir(parents=True, exist_ok=False)
    try:
        views = {}
        for view in VIEWS:
            rgb, depth = camera.render_rgbd(plant.data, view)
            patches = reference_patches(rgb, depth, camera.intrinsics)
            file = out / f"{view}.npz"
            np.savez_compressed(file, rgb=rgb, depth_m=depth)
            views[view] = {"file": file.name, "sha256": ocm.sha(file.read_bytes()),
                           "reference_pixels_by_marker": [len(patch[1]) for patch in patches]}
    finally:
        camera.close()
    if plant.data.time != 0:
        raise ValueError("fixture reference must be acquired from the initial static scene")
    ocm.as_json(out / "manifest.json", {
        "campaign": CAMPAIGN, "case": REFERENCE_CASE, "time_s": plant.data.time,
        "intrinsics": asdict(camera.intrinsics), "views": views, "policy": POLICY,
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "base_model_sha256": plant.model_sha, "scene_sha256": plant.scene_sha,
        "mesh_sha256": plant.mesh_sha,
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes()) for name in SCENE_SOURCES},
        "diagnostic_sha256": ocm.sha(Path(__file__).read_bytes()),
    })


def read_images(path):
    with np.load(path, allow_pickle=False) as image:
        return image["rgb"], image["depth_m"]


def load_reference(directory):
    manifest = load(directory / "manifest.json")
    if (manifest["campaign"] != CAMPAIGN or manifest["case"] != REFERENCE_CASE
            or manifest["time_s"] != 0 or manifest["policy"] != POLICY or set(manifest["views"]) != set(VIEWS)):
        raise ValueError("incompatible static fixture reference")
    camera = Intrinsics(**manifest["intrinsics"])
    patches = {}
    for view in VIEWS:
        entry = manifest["views"][view]
        path = directory / f"{view}.npz"
        if entry["file"] != path.name or entry["sha256"] != ocm.sha(path.read_bytes()):
            raise ValueError(f"fixture image integrity failure: {view}")
        patches[view] = reference_patches(*read_images(path), camera)
    return manifest, camera, patches


def compatible_campaign(reference, manifest, capture):
    if any(manifest[key] != reference[key] for key in ("base_model_sha256", "mesh_sha256", "engine")):
        return False
    if any(reference["source_sha256"][name] != manifest["source_sha256"].get(name) for name in SCENE_SOURCES):
        return False
    if manifest["case"] == REFERENCE_CASE and manifest["scene_sha256"] != reference["scene_sha256"]:
        return False
    return capture["intrinsics"] == reference["intrinsics"]


def summarize(rows, profile):
    items = [(row, row["profiles"][profile]) for row in rows]
    native_valid = [item for _, item in items if item["pose"]["issue"] is None]
    exceedances = [(row, item) for row, item in items if item["pose"].get("exceeds_prior_axis_reserve")]
    passed = [item for item in native_valid if item["fixture"]["outcome"] == "PASS"]
    measured = [item["fixture"]["max_marker_p90_mm"] for _, item in items
                if item["fixture"]["max_marker_p90_mm"] is not None]
    return {
        "frames": len(items), "native_valid": len(native_valid),
        "fixture_outcomes": dict(Counter(item["fixture"]["outcome"] for _, item in items)),
        "native_valid_passing_fixture": len(passed),
        "max_marker_p90_mm": max(measured, default=None),
        "native_empirical_reserve_exceedances": len(exceedances),
        "remaining_exceedances": [
            {**{key: row[key] for key in ("case", "view", "station_mm")},
             "axis_overstatement_mm": item["pose"]["axis_overstatement_mm"],
             "max_marker_p90_mm": item["fixture"]["max_marker_p90_mm"]}
            for row, item in exceedances if item["fixture"]["outcome"] == "PASS"
        ],
        "original_shadow_positive_count": sum(item["pose"]["original_shadow_positive"] for item in native_valid),
    }


def replay(args):
    reference, camera, patches = load_reference(args.reference)
    prior = load(args.prior)["clearance_envelope_diagnostic"]
    reserve = np.asarray(prior["tentative_reserve_mm"])
    rows, cases, lineage = [], {}, {}
    for case in CASES:
        directory = args.runs / case
        manifest, archived, paths = campaign_frames(directory, case)
        if not compatible_campaign(reference, manifest, archived):
            raise ValueError(f"challenge capture and static reference disagree: {case}")
        cases[case] = archived["frozen_route"]
        lineage[case] = ocm.sha((directory / "manifest.json").read_bytes())
        for sample in archived["samples"]:
            rgb, depth = read_images(paths[sample["file"]])
            view = sample["view"]
            profiles = {}
            for name, profile in CHALLENGES.items():
                fixture = check_frame(*perturb(rgb, depth, profile), camera, patches[view])
                pose = replay_frame(rgb, depth, profile, camera, archived["geometry"], sample, reserve)
                profiles[name] = {"fixture": fixture, "pose": pose}
            rows.append({"case": case, "station_mm": sample["station_mm"], "view": view, "profiles": profiles})
    by_profile = {name: summarize(rows, name) for name in CHALLENGES}
    controlled = [row["profiles"]["clean"]["pose"]["matches_clean_controller_pose"]
                  for row in rows if row["profiles"]["clean"]["pose"].get("matches_clean_controller_pose") is not None]
    checks = {
        "archived_air_floor_and_c5_blocked": all(
            route["terminal"] == "STATIONS_COMPLETE" and route["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M
            and route["c5"]["result"] == "BLOCKED" and route["c5"]["insert_commands"] == 0
            for route in cases.values()
        ),
        "clean_same_camera_pose_replayed": len(controlled) == len(CASES) * len(STATIONS_M) and all(controlled),
        "blackout_always_lacks_reference_support": (
            by_profile["blank_rgb"]["fixture_outcomes"] == {"FIXTURE_SUPPORT_MISSING": len(rows)}
        ),
    }
    final = [row for row in rows if row["station_mm"] == 30]
    ocm.as_json(args.out, {
        "reference": reference, "reference_manifest_sha256": ocm.sha((args.reference / "manifest.json").read_bytes()),
        "archived_capture_manifest_sha256": lineage, "checks": checks, "cases": cases,
        "prior_empirical_axis_reserve_mm": reserve.tolist(), "prior_sha256": ocm.sha(args.prior.read_bytes()),
        "profiles": {name: asdict(profile) for name, profile in CHALLENGES.items()}, "all_stations": by_profile,
        "final_30mm_station": {name: summarize(final, name) for name in CHALLENGES},
        "frames": len(rows), "replays": len(rows) * len(CHALLENGES),
        "source_sha256": ocm.sha(Path(__file__).read_bytes()), "motion_from_replay": False, "insert_commands": 0,
    })
    if args.frames_out is not None:
        ocm.as_json(args.frames_out, {"rows": rows})
    if not all(checks.values()):
        raise SystemExit(f"replay checks failed: {[name for name, ok in checks.items() if not ok]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    acquire = commands.add_parser("capture")
    acquire.add_argument("--out", type=Path, required=True)
    check = commands.add_parser("replay")
    check.add_argument("--reference", type=Path, required=True)
    check.add_argument("--runs", type=Path, required=True)
    check.add_argument("--prior", type=Path, default=ocm.ROOT / "evidence/20261208_ocm_leveling/summary.json")
    check.add_argument("--out", type=Path, required=True)
    check.add_argument("--frames-out", type=Path)
    args = parser.parse_args()
    if args.command == "capture":
        import mujoco
        capture(args.out, mujoco)
    else:
        replay(args)


if __name__ == "__main__":
    main()
