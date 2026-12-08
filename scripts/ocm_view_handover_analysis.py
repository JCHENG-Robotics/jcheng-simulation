#!/usr/bin/env python3
"""Verify applied handover commands, failure stops and preserved C5 gating."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M
from ocm_view_handover import BACKUP, CASES, FAULT_STATION_M, PRIMARY


EXPECTED_STOPS = {
    "both_loss": "MARKERS_UNAVAILABLE",
    "biased_backup": "FIXTURE_DATUM_MISMATCH",
    "drift_after_handover": "FIXTURE_DATUM_MISMATCH",
    "both_visible_bias": "VIEW_DISAGREEMENT",
    "no_datum": "FIXTURE_DATUM_UNAVAILABLE",
}


def load(path):
    return json.loads(path.read_bytes())


def read_runs(directory):
    manifests, cases = {}, {}
    for name, arms in CASES.items():
        rows = {}
        manifests[name] = []
        for path in sorted((directory / name).glob("*/manifest.json")):
            manifest = load(path)
            if manifest["case"] != name:
                raise ValueError(f"unexpected campaign case: {path}")
            for key, digest in manifest["artifacts"].items():
                event_path = path.parent / key
                if ocm.sha(event_path.read_bytes()) != digest or key != f"{event_path.stem}.json":
                    raise ValueError(f"artifact digest mismatch: {event_path}")
                row = load(event_path)
                if row["arm"] != event_path.stem or row["arm"] in rows:
                    raise ValueError(f"invalid or duplicated arm: {event_path}")
                rows[row["arm"]] = row
            manifests[name].append(manifest)
        if set(rows) != set(arms):
            raise ValueError(f"incomplete case {name}: {sorted(rows)}")
        cases[name] = rows
    if len({json.dumps(manifest["source_sha256"], sort_keys=True)
            for batch in manifests.values() for manifest in batch}) != 1:
        raise ValueError("campaign was not run on one source snapshot")
    return cases, manifests


def measured_gap_mm(record, rim_mm):
    return 1000 * leveling.bottom_z_m(np.asarray(record["truth"]["T_S_O_truth"])) - rim_mm


def summary(episode):
    result = episode["result"]
    records = result["records"]
    command_indices = [window["input_record_index"] for window in result["windows"]]
    timed_commands = list(zip(result["windows"], (records[index] for index in command_indices)))
    active_commands = [(window, record) for window, record in timed_commands
                       if record["observation"].get("handover_active")]
    chosen = [(window, record["observation"]) for window, record in active_commands]
    final_state = records[-1]["truth"]
    final_obs = records[-1]["observation"]
    fault_points = [record for record in records if record["observation"].get("unavailable_views")
                    or record["observation"].get("model_injected_backup_shift_mm")]
    first_fault = fault_points[0] if fault_points else None
    first_drift_s = next((record["truth"]["t_s"] for record in fault_points
                          if record["observation"]["model_injected_backup_shift_mm"]), None)
    active_views = [obs["tray_view"] for _, obs in chosen]
    recovered_frames = sum(
        obs.get("usable_views") == [PRIMARY, BACKUP] for _, obs in chosen
        if obs["tray_view"] == BACKUP
    )
    correct_source = all(
        window["source"] == ocm.VISION and ocm.data_quality(obs) is None
        and obs["tray_view"] == obs["slot_view"] and obs["stamp_s"] == record["truth"]["t_s"]
        and (not obs.get("handover_active")
             or (obs["datum_latched"] and obs["tray_view"] in obs["usable_views"]))
        for window, record in timed_commands for obs in (record["observation"],)
    )
    timed = all(np.isclose(record["truth"]["t_s"] + window["elapsed_s"],
                           records[index + 1]["truth"]["t_s"], atol=1e-8, rtol=0)
                for index, (window, record) in zip(command_indices, timed_commands))
    timed = timed and np.isclose(
        records[0]["truth"]["t_s"] + sum(window["elapsed_s"] for window in result["windows"]),
        final_state["t_s"], atol=1e-8, rtol=0
    )
    all_held = all(record["truth"]["grasp_bilateral"] and not any(
        record["truth"]["tray_contacts"].get(body) for body in ("slot_plate", "world")
    ) for record in records) and result["terminal"] != "CONTACT_OR_GRASP_LOSS"
    stop = {
        "time_s": final_state["t_s"], "gap_mm": measured_gap_mm(records[-1], result["fixture_top_mm"]),
        "issue": ocm.data_quality(final_obs),
        "unavailable_views": final_obs.get("unavailable_views"),
        "fixture_datum_residuals": final_obs.get("fixture_datum_residuals"),
    }
    return {
        "terminal": result["terminal"], "stations_mm": [station["target_gap_mm"] for station in result["stations"]],
        "drive_windows": len(command_indices), "active_motion_camera_counts": dict(Counter(active_views)),
        "active_motion_view_transitions": sum(a != b for a, b in zip(active_views, active_views[1:])),
        "backup_commands_after_primary_recovery": recovered_frames,
        "first_injected_fault": {
            "time_s": first_fault["truth"]["t_s"],
            "gap_mm": measured_gap_mm(first_fault, result["fixture_top_mm"]),
            "unavailable_views": first_fault["observation"]["unavailable_views"],
        } if first_fault else None,
        "first_injected_backup_drift_s": first_drift_s,
        "stop": stop,
        "minimum_physics_gap_mm": result["minimum_physics_gap_mm"],
        "final_xy_mm": final_state["xy_error_mm"],
        "final_tilt_deg": float(np.linalg.norm(leveling.tilt_deg(
            np.asarray(final_state["T_S_O_truth"])[:3, :3]))),
        "c5": result["final_c5_preflight"],
        "no_command_from_bad_frame": correct_source and timed and len(set(command_indices)) == len(command_indices)
        and (stop["issue"] is None or len(records) - 1 not in command_indices),
        "no_contact_or_grasp_loss": all_held,
    }


def frozen_routes(cases, previous):
    result = {}
    for case, arms in cases.items():
        recorded = load(previous / f"{case}.json")
        live = arms["clean"]
        truth = [live["result"]["records"][row["record_index"]]["truth"]
                 for row in live["result"]["stations"]]
        expected = [row["truth"] for row in recorded["stations"]]
        errors_mm = [1000 * np.linalg.norm(np.asarray(left["T_S_O_truth"])[:3, 3]
                                           - np.asarray(right["T_S_O_truth"])[:3, 3])
                     for left, right in zip(truth, expected)]
        result[case] = {
            "same_physics": recorded["physics_sha256"] == live["physics_sha256"],
            "same_station_truth": truth == expected,
            "same_final_c5_reason": recorded["route_final_c5"]["reason"] == live["result"]["final_c5_preflight"]["reason"],
            "max_matched_station_translation_difference_mm": float(max(errors_mm)) if errors_mm else None,
        }
    return result


def run(args):
    raw, manifests = read_runs(args.runs)
    rows = {case: {arm: summary(episode) for arm, episode in arms.items()} for case, arms in raw.items()}
    nominal = frozen_routes(raw, args.baseline)
    accepted = [row for arms in rows.values() for arm, row in arms.items() if arm not in EXPECTED_STOPS]
    rejected = {case: {arm: row for arm, row in arms.items() if arm in EXPECTED_STOPS}
                for case, arms in rows.items()}
    independent = [row["primary_loss"] for row in rows.values()]
    immediate = [(arm, row) for arms in rejected.values() for arm, row in arms.items()
                 if arm != "drift_after_handover"]
    late = rejected["center_step"]["drift_after_handover"]
    transient = rows["center_step"]["transient_primary_loss"]
    all_rows = [row for arms in rows.values() for row in arms.values()]
    checks = {
        "clean_baseline_physics_and_station_truth_preserved": all(
            all(row[key] for key in ("same_physics", "same_station_truth", "same_final_c5_reason"))
            for row in nominal.values()
        ),
        "clean_and_single_loss_paths_reach_four_stations": all(
            row["terminal"] == "STATIONS_COMPLETE" and row["stations_mm"] == [1000 * x for x in STATIONS_M]
            for row in accepted
        ),
        "primary_loss_hands_actual_commands_to_backup_once": all(
            row["active_motion_camera_counts"].get(BACKUP, 0) > 0 and row["active_motion_view_transitions"] == 1
            and 1000 * STATIONS_M[2] < row["first_injected_fault"]["gap_mm"] < 1000 * FAULT_STATION_M
            for row in independent
        ),
        "backup_loss_leaves_primary_in_control": all(
            arms["backup_loss"]["active_motion_camera_counts"].keys() == {PRIMARY}
            for arms in rows.values() if "backup_loss" in arms
        ),
        "primary_recovery_does_not_flip_authority": transient["active_motion_view_transitions"] == 1
        and transient["backup_commands_after_primary_recovery"] > 0,
        "known_negative_controls_stop_on_first_bad_frame": all(
            row["terminal"] == EXPECTED_STOPS[arm] and row["stop"]["issue"] == EXPECTED_STOPS[arm]
            and row["stop"]["time_s"] == row["first_injected_fault"]["time_s"]
            and row["active_motion_camera_counts"].get(BACKUP, 0) == 0
            for arm, row in immediate
        ),
        "drift_after_valid_handover_stops": late["terminal"] == EXPECTED_STOPS["drift_after_handover"]
        and late["stop"]["time_s"] == late["first_injected_backup_drift_s"]
        and late["active_motion_camera_counts"].get(BACKUP, 0) == 2 and late["stop"]["gap_mm"] > 40,
        "every_dispatched_command_uses_its_fresh_valid_camera_sample": all(
            row["no_command_from_bad_frame"] for row in all_rows
        ),
        "protected_air_gap_and_bilateral_contact": all(
            row["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M
            and row["no_contact_or_grasp_loss"] for row in all_rows
        ),
        "original_c5_blocked_and_zero_insert_commands": all(
            row["c5"]["result"] == "BLOCKED" and row["c5"]["insert_commands"] == 0 for row in all_rows
        ),
    }
    ocm.as_json(args.out, {
        "checks": checks, "cases": rows, "clean_baselines": nominal, "manifests": manifests,
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    })
    if not all(checks.values()):
        raise SystemExit(f"handover checks failed: {[key for key, passed in checks.items() if not passed]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
