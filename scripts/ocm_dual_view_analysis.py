#!/usr/bin/env python3
"""Select on the development scene and audit the separate camera confirmation."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import ocm_mujoco as ocm
from ocm_dual_view import CANDIDATES, HOLDOUT, ORIGINAL_TOP, PRIMARY, SCREEN
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M


RELATIVE_LIMIT_MM = 0.12
RELATIVE_ANGLE_LIMIT_DEG = 0.15
STATION_MM = [1000 * station for station in STATIONS_M]


def load(path):
    return json.loads(path.read_bytes())


def campaign(directory, phase, cases):
    manifest = load(directory / "manifest.json")
    if manifest["phase"] != phase or manifest["cases"] != list(cases):
        raise ValueError(f"unexpected {phase} campaign coverage")
    if set(manifest["artifacts"]) != {f"{case}.json" for case in cases}:
        raise ValueError(f"incomplete {phase} evidence")
    records = {}
    for name, digest in manifest["artifacts"].items():
        path = directory / name
        if ocm.sha(path.read_bytes()) != digest:
            raise ValueError(f"artifact checksum mismatch: {name}")
        records[path.stem] = load(path)
    return manifest, records


def summarize(observations):
    usable = [row for row in observations if row["issue"] is None]
    return {
        "usable_stations": len(usable), "total_stations": len(observations),
        "reasons": dict(Counter(row["issue"] for row in observations if row["issue"])),
        "selected_views": dict(Counter(row["observation"]["tray_view"] for row in usable)),
        "max_relative_error_mm": max((row["relative_error_mm"] for row in usable), default=None),
        "max_relative_angle_error_deg": max((row["relative_angle_error_deg"] for row in usable), default=None),
        "max_fixture_base_error_mm": max((row["fixture_base_error_mm"] for row in usable), default=None),
        "max_clearance_overstatement_mm": (
            np.max([row["clearance_overstatement_mm"] for row in usable], axis=0).tolist() if usable else None
        ),
    }


def choose(screen_case):
    if [row["station_mm"] for row in screen_case["stations"]] != STATION_MM:
        raise ValueError("development case did not reach all screen stations")
    names = ("original_top_only", "primary_only", *CANDIDATES)
    metrics = {name: summarize([row["readings"][name] for row in screen_case["stations"]])
               for name in names}
    rank = sorted(CANDIDATES, key=lambda name: (
        -metrics[name]["usable_stations"],
        metrics[name]["max_relative_error_mm"] if metrics[name]["usable_stations"] else float("inf"),
        name,
    ))
    return {"selected": rank[0], "rank": rank, "metrics": metrics}


def camera_config(manifest, names=None):
    """Camera setup a campaign declares, optionally restricted to some mounts.

    Screening records every candidate; confirmation keeps only the originals
    and the selected backup. Comparing the whole layout would therefore always
    fail, so callers pass the mounts that must actually stay installed.
    """
    try:
        layout = manifest["camera_layout"]
        fovy = manifest["camera_fovy_deg"]
    except KeyError as error:
        raise ValueError(f"campaign manifest lacks {error.args[0]!r}") from error
    if names is None:
        return {"camera_layout": layout, "camera_fovy_deg": fovy}
    missing = sorted(set(names) - set(layout))
    if missing:
        raise ValueError(f"campaign manifest lacks mounts: {missing}")
    return {
        "camera_layout": {name: layout[name] for name in sorted(names)},
        "camera_fovy_deg": fovy,
    }


def complete_stations(case):
    """A confirmation case counts only if it reached the full station list."""
    return [row["station_mm"] for row in case["stations"]] == STATION_MM


def frozen_route(case, previous):
    stations = previous["result"]["stations"]
    original = [previous["result"]["records"][row["record_index"]]["truth"] for row in stations]
    measured = [row["truth"] for row in case["stations"]]
    return (case["physics_sha256"] == previous["physics_sha256"] and measured == original
            and case["minimum_physics_gap_mm"] == previous["result"]["minimum_physics_gap_mm"]
            and case["route_final_c5"] == previous["result"]["final_c5_preflight"])


def pose_error_within_limit(records):
    return all(reading["issue"] is None and reading["relative_error_mm"] <= RELATIVE_LIMIT_MM
               and reading["relative_angle_error_deg"] <= RELATIVE_ANGLE_LIMIT_DEG for reading in records)


def run(args):
    screen_manifest, screen_cases = campaign(args.screen, "screen", SCREEN)
    selection = choose(screen_cases[SCREEN[0]])
    if args.confirm is None:
        print(selection["selected"])
        return
    manifest, cases = campaign(args.confirm, "confirm", (*SCREEN, *HOLDOUT))
    if manifest["backup"] != selection["selected"]:
        raise ValueError("confirmation used a different backup from the development-only selection")
    retained_mounts = (PRIMARY, ORIGINAL_TOP, selection["selected"])
    original_cases = ("center_step", "y_pos")
    frozen = {name: frozen_route(cases[name], load(args.baseline / f"{name}-descent.json"))
              for name in original_cases}
    case_results = {}
    all_policies = {}
    for name, case in cases.items():
        stations = []
        for station in case["stations"]:
            metrics = {policy: {
                "issue": row["issue"], "view": row["observation"].get("tray_view"),
                "relative_error_mm": row.get("relative_error_mm"),
                "relative_angle_error_deg": row.get("relative_angle_error_deg"),
                "fixture_base_error_mm": row.get("fixture_base_error_mm"), "c5": row["c5"],
            } for policy, row in station["readings"].items()}
            stations.append({"station_mm": station["station_mm"], "xy_mm": station["truth"]["xy_error_mm"],
                             "metrics": metrics})
        case_results[name] = {
            "terminal": case["trajectory_terminal"], "minimum_physics_gap_mm": case["minimum_physics_gap_mm"],
            "route_final_c5": case["route_final_c5"], "stations": stations,
        }
        for station in case["stations"]:
            for policy, row in station["readings"].items():
                all_policies.setdefault(policy, []).append(row)
    holdout_reached = [name for name in HOLDOUT if complete_stations(cases[name])]
    checks = {
        "frozen_routes_preserved": all(frozen.values()),
        # Every declared confirmation case, not just the ones that produced
        # rows, must reach all four stations: an early stop must fail here.
        "declared_independent_holdout_reached": set(holdout_reached) == set(HOLDOUT),
        "all_confirmation_cases_cover_declared_stations": all(
            complete_stations(case) for case in cases.values()
        ),
        # Only the mounts retained for confirmation matter: the two originals
        # and the selected backup. Unused screening candidates need not remain
        # installed, but the retained ones must not move or change intrinsics.
        "selected_camera_config_matches_screen": (
            camera_config(manifest, retained_mounts)
            == camera_config(screen_manifest, retained_mounts)
        ),
        "both_single_camera_paths_within_pose_limits": all(
            pose_error_within_limit(all_policies[policy]) for policy in ("primary_only", "backup_only")
        ),
        "clean_pair_and_small_bias_keep_same_camera_pose": all(
            pose_error_within_limit(all_policies[policy]) for policy in ("new_pair", "small_backup_bias")
        ),
        "both_occluded_is_rejected": all(row["issue"] == "MARKERS_UNAVAILABLE"
                                         for row in all_policies["both_occluded"]),
        "large_pair_bias_is_rejected": all(row["issue"] == "VIEW_DISAGREEMENT"
                                            for row in all_policies["large_backup_bias"]),
        "original_c5_always_blocked": all(
            row["c5"]["result"] == "BLOCKED" and row["c5"]["insert_commands"] == 0
            for rows in all_policies.values() for row in rows
        ) and all(case["route_final_c5"]["result"] == "BLOCKED"
                  and case["route_final_c5"]["insert_commands"] == 0 for case in cases.values()),
        "positive_air_floor_all_routes": all(case["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M
                                             for case in cases.values()),
    }
    ocm.as_json(args.out, {
        "screen_manifest": screen_manifest, "confirmation_manifest": manifest,
        "development_only_selection": selection, "preserved_frozen_routes": frozen,
        "holdout_cases_with_stations": holdout_reached,
        "diagnostic_relative_limits": {"mm": RELATIVE_LIMIT_MM, "angle_deg": RELATIVE_ANGLE_LIMIT_DEG},
        "checks": checks, "policies": {name: summarize(rows) for name, rows in all_policies.items()},
        "confirmation_cases": case_results,
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    })
    if not all(checks.values()):
        raise SystemExit(f"failed comparison checks: {[name for name, passed in checks.items() if not passed]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--screen", type=Path, required=True)
    parser.add_argument("--confirm", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    if args.confirm and (args.baseline is None or args.out is None):
        parser.error("--confirm requires --baseline and --out")
    run(args)


if __name__ == "__main__":
    main()
