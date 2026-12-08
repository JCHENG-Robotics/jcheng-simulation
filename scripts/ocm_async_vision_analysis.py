#!/usr/bin/env python3
"""Verify causal timestamp checks and command provenance for the timed OCM campaign."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_async_vision import CASES, MAX_SKEW_S, WITNESS
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M
from ocm_view_handover import BACKUP, PRIMARY


STOP_REASONS = {
    "witness_stale": "WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE",
    "witness_skew": "TIME_COHERENT_CONTROL_UNAVAILABLE",
    "startup_skew": "TIME_COHERENT_DATUM_REQUIRED",
    "both_controls_stale": "CONTROL_FRAMES_UNAVAILABLE",
}
FAULT_TO_BACKUP = {
    "primary_stale": "STALE_OBSERVATION",
    "primary_skew": None,
    "future_primary": "INVALID_OBSERVATION_TIMESTAMP",
}
EPSILON = 1e-9


def load(path):
    return json.loads(path.read_bytes())


def read_runs(directory, case_map=CASES, campaign="ocm-asynchronous-rgbd-approach"):
    manifests, cases = {}, {}
    for case, arms in case_map.items():
        manifests[case] = []
        cases[case] = {}
        for path in sorted((directory / case).glob("*/manifest.json")):
            manifest = load(path)
            if manifest["case"] != case or manifest["campaign"] != campaign:
                raise ValueError(f"unexpected manifest: {path}")
            if set(manifest["artifacts"]) != {f"{arm}.json" for arm in manifest["arms"]}:
                raise ValueError(f"unexpected arm manifest: {path}")
            for filename, digest in manifest["artifacts"].items():
                artifact = path.parent / filename
                if ocm.sha(artifact.read_bytes()) != digest:
                    raise ValueError(f"bad checksum: {artifact}")
                record = load(artifact)
                arm = artifact.stem
                if arm in cases[case] or arm != record["arm"]:
                    raise ValueError(f"duplicate or mismatched arm: {artifact}")
                cases[case][arm] = record
            manifests[case].append(manifest)
        if set(cases[case]) != set(arms):
            raise ValueError(f"incomplete campaign case {case}")
    if len({json.dumps(manifest["source_sha256"], sort_keys=True)
            for batch in manifests.values() for manifest in batch}) != 1:
        raise ValueError("physical trials span more than one source snapshot")
    return cases, manifests


def true_gap_mm(record, rim_mm):
    return 1000 * leveling.bottom_z_m(np.asarray(record["truth"]["T_S_O_truth"])) - rim_mm


def timed_command(observation, time):
    frames = observation["stream_frames"]
    control = observation["tray_view"]
    coherent = observation["coherent_control_views"]
    if control not in coherent or not observation["datum_latched"]:
        return False, None
    chosen = frames[control]
    times = [frames[view]["reported_capture_s"] for view in (*coherent, WITNESS)]
    span = max(times) - min(times)
    return (
        chosen["reported_capture_s"] == observation["stamp_s"]
        and observation["stamp_s"] < time
        and all(
            frames[view]["issue"] is None
            and 0 < time - frames[view]["reported_capture_s"] <= ocm.MAX_AGE_S
            and frames[view]["reported_capture_s"] == frames[view]["physical_capture_s"]
            and frames[view]["physical_capture_s"] <= frames[view]["delivery_s"] <= time + EPSILON
            for view in (*coherent, WITNESS)
        )
        and span <= MAX_SKEW_S + EPSILON,
        span,
    )


def episode_summary(episode):
    result = episode["result"]
    records, windows = result["records"], result["windows"]
    final = records[-1]
    active = []
    input_and_time_ok = True
    for window in windows:
        record = records[window["input_record_index"]]
        obs = record["observation"]
        valid = ocm.data_quality(obs) is None and obs["source"] == ocm.VISION and obs["tray_view"] == obs["slot_view"]
        if not valid:
            input_and_time_ok = False
            continue
        if obs.get("async_active"):
            causal, span = timed_command(obs, record["truth"]["t_s"])
            input_and_time_ok &= causal
            active.append((obs, span))
    active_views = [obs["tray_view"] for obs, _ in active]
    hit = [record for record in records if record["observation"].get("injected_timing_fault")]
    after_fault = [(obs, span) for obs, span in active if obs["injected_timing_fault"]]
    return {
        "terminal": result["terminal"], "windows": len(windows),
        "stations_mm": [row["target_gap_mm"] for row in result["stations"]],
        "active_motion_views": dict(Counter(active_views)),
        "motion_switches": sum(a != b for a, b in zip(active_views, active_views[1:])),
        "motion_views_after_fault": dict(Counter(obs["tray_view"] for obs, _ in after_fault)),
        "primary_issues_after_fault": dict(Counter(str(obs["stream_frames"][PRIMARY]["issue"])
                                                   for obs, _ in after_fault)),
        "max_accepted_control_age_ms": 1000 * max((obs["age_s"] for obs, _ in active), default=0.0),
        "max_accepted_stream_spread_ms": 1000 * max((span for _, span in active if span is not None), default=0.0),
        "first_fault_s": hit[0]["truth"]["t_s"] if hit else None,
        "last_time_s": final["truth"]["t_s"],
        "last_gap_mm": true_gap_mm(final, result["fixture_top_mm"]),
        "last_vision_issue": ocm.data_quality(final["observation"]),
        "last_stream_frames": final["observation"].get("stream_frames"),
        "datum_latched_at_stop": final["observation"].get("datum_latched"),
        "minimum_physics_gap_mm": result["minimum_physics_gap_mm"],
        "final_xy_mm": final["truth"]["xy_error_mm"],
        "c5": result["final_c5_preflight"],
        "input_and_time_ok": input_and_time_ok and bool(np.isclose(
            records[0]["truth"]["t_s"] + sum(window["elapsed_s"] for window in windows),
            final["truth"]["t_s"], atol=EPSILON, rtol=0
        )),
        "contact_or_loss": result["terminal"] == "CONTACT_OR_GRASP_LOSS" or any(
            not row["truth"]["grasp_bilateral"] or any(
                row["truth"]["tray_contacts"].get(body) for body in ("slot_plate", "world")
            ) for row in records
        ),
    }


def run(args):
    cases, manifests = read_runs(args.runs)
    rows = {case: {arm: episode_summary(episode) for arm, episode in batch.items()} for case, batch in cases.items()}
    before = {}
    for case, arms in cases.items():
        earlier = load(args.baseline / case / "clean.json")
        before[case] = {
            "same_physics": earlier["physics_sha256"] == arms["nominal"]["physics_sha256"],
            "synchronous_windows": len(earlier["result"]["windows"]),
            "synchronous_final_xy_mm": earlier["result"]["records"][-1]["truth"]["xy_error_mm"],
            "async_final_xy_mm": rows[case]["nominal"]["final_xy_mm"],
        }
    all_rows = [(arm, row) for batch in rows.values() for arm, row in batch.items()]
    neutral = [batch["nominal"] for batch in rows.values()]
    completed = [row for arm, row in all_rows if arm not in STOP_REASONS]
    stopped = [(arm, row) for arm, row in all_rows if arm in STOP_REASONS]
    timing_handover = [(arm, row) for arm, row in all_rows if arm in FAULT_TO_BACKUP]
    startup = rows["center_step"]["startup_skew"]
    checks = {
        "same_physics_as_synchronous_control": all(row["same_physics"] for row in before.values()),
        "success_paths_complete_original_four_stations": all(
            row["terminal"] == "STATIONS_COMPLETE" and row["stations_mm"] == [1000 * gap for gap in STATIONS_M]
            for row in completed
        ),
        "nominal_frames_are_historical_and_do_not_switch": all(
            row["motion_switches"] == 0 and row["max_accepted_stream_spread_ms"] > 0
            and row["max_accepted_control_age_ms"] > 0 for row in neutral
        ),
        "late_skewed_or_future_primary_switches_once_to_fresh_backup": all(
            row["motion_switches"] == 1 and row["motion_views_after_fault"].keys() == {BACKUP}
            and row["primary_issues_after_fault"].keys() == {str(FAULT_TO_BACKUP[arm])}
            for arm, row in timing_handover
        ),
        "negative_controls_stop_at_first_unusable_update": all(
            row["terminal"] == row["last_vision_issue"] == STOP_REASONS[arm]
            and row["first_fault_s"] == row["last_time_s"] and 40 < row["last_gap_mm"] <= 82
            for arm, row in stopped
        ),
        "no_time_incoherent_datum_is_latched": not startup["datum_latched_at_stop"]
        and not startup["active_motion_views"] and startup["stations_mm"] == [80.0],
        "every_applied_command_has_causal_fresh_coherent_inputs": all(row["input_and_time_ok"] for _, row in all_rows),
        "contact_grasp_and_air_floor_preserved": all(
            not row["contact_or_loss"] and row["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M
            for _, row in all_rows
        ),
        "original_c5_blocked_zero_insertion_commands": all(row["c5"]["result"] == "BLOCKED"
                                                         and row["c5"]["insert_commands"] == 0 for _, row in all_rows),
    }
    ocm.as_json(args.out, {
        "checks": checks, "cases": rows, "matched_synchronous_cases": before, "manifests": manifests,
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    })
    if not all(checks.values()):
        raise SystemExit(f"timing checks failed: {[key for key, passed in checks.items() if not passed]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
