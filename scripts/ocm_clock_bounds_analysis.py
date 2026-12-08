#!/usr/bin/env python3
"""Audit recorded interval and queue decisions against the actual frame times."""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_async_vision_analysis import load, read_runs, true_gap_mm
from ocm_clock_bounds import BACKUP, CASES, EPSILON, MAX_SKEW_S, PRIMARY, SYNC_TTL_S, WITNESS
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M


STOP_CASES = {"raw_local", "witness_jump", "witness_sync_loss"}
BACKUP_CASES = {"primary_jump": "CLOCK_OFFSET_DISCONTINUITY", "queue_primary": "STALE_OBSERVATION"}


def normalized(data):
    if isinstance(data, dict):
        return {key: normalized(value) for key, value in data.items() if key != "render_estimate_ms"}
    if isinstance(data, list):
        return [normalized(value) for value in data]
    return data


def authorized_group(obs, now):
    frames = obs["stream_frames"]
    accepted = obs["coherent_control_views"]
    actual = (*accepted, WITNESS)
    intervals = [frames[view]["capture_interval"] for view in actual]
    span = max(i["latest"] for i in intervals) - min(i["earliest"] for i in intervals)
    correct = (
        obs["tray_view"] in accepted and obs["datum_latched"]
        and obs["stamp_s"] == frames[obs["tray_view"]]["reported_capture_s"]
        and span <= MAX_SKEW_S + EPSILON
        and all(
            frames[view]["issue"] is None
            and band["earliest"] - EPSILON <= frames[view]["physical_capture_s"] <= band["latest"] + EPSILON
            and now - band["earliest"] <= ocm.MAX_AGE_S + EPSILON
            and band["latest"] <= frames[view]["delivery_s"] + EPSILON <= now + 2 * EPSILON
            for view, band in zip(actual, intervals)
        )
    )
    return correct, 1000 * span, 1000 * max(band["latest"] - band["earliest"] for band in intervals)


def episode_summary(file):
    result = file["result"]
    records = result["records"]
    final = records[-1]
    obs_final = final["observation"]
    active = []
    checked = True
    for window in result["windows"]:
        record = records[window["input_record_index"]]
        obs = record["observation"]
        checked &= (ocm.data_quality(obs) is None and obs["source"] == ocm.VISION
                    and obs["tray_view"] == obs["slot_view"])
        if obs.get("async_active"):
            valid, span, width = authorized_group(obs, record["truth"]["t_s"])
            checked &= valid
            active.append((obs, span, width))
    after = [obs for obs, _, _ in active if obs["injected_timing_fault"]]
    injected = [row for row in records if row["observation"].get("injected_timing_fault")]
    selected = [obs["tray_view"] for obs, _, _ in active]
    return {
        "terminal": result["terminal"], "drive_windows": len(result["windows"]),
        "stations_mm": [row["target_gap_mm"] for row in result["stations"]],
        "motion_views": dict(Counter(selected)),
        "motion_switches": sum(a != b for a, b in zip(selected, selected[1:])),
        "motion_views_after_fault": dict(Counter(obs["tray_view"] for obs in after)),
        "primary_issues_after_fault": dict(Counter(str(obs["stream_frames"][PRIMARY]["issue"]) for obs in after)),
        "primary_packet_reorder_windows": sum(
            obs["stream_frames"][PRIMARY]["older_packet_arrived_later"]
            and (obs["stream_frames"][PRIMARY]["selected_capture_sequence_ms"]
                 > obs["stream_frames"][PRIMARY]["last_arrival_capture_sequence_ms"])
            for obs in after
        ),
        "max_accepted_group_span_ms": max((span for _, span, _ in active), default=0.0),
        "max_accepted_frame_interval_ms": max((width for _, _, width in active), default=0.0),
        "first_injected_fault_s": injected[0]["truth"]["t_s"] if injected else None,
        "last_time_s": final["truth"]["t_s"], "last_gap_mm": true_gap_mm(final, result["fixture_top_mm"]),
        "last_stream_frames": obs_final.get("stream_frames"),
        "minimum_physics_gap_mm": result["minimum_physics_gap_mm"],
        "final_xy_mm": final["truth"]["xy_error_mm"],
        "final_tilt_deg": float(np.linalg.norm(leveling.tilt_deg(np.asarray(final["truth"]["T_S_O_truth"])[:3, :3]))),
        "no_contact_or_grasp_loss": result["terminal"] != "CONTACT_OR_GRASP_LOSS" and all(
            row["truth"]["grasp_bilateral"] and not any(
                row["truth"]["tray_contacts"].get(body) for body in ("world", "slot_plate")
            ) for row in records
        ),
        "causal_interval_for_every_command": checked and bool(np.isclose(
            records[0]["truth"]["t_s"] + sum(window["elapsed_s"] for window in result["windows"]),
            final["truth"]["t_s"], atol=EPSILON, rtol=0
        )),
        "datum_latched": obs_final.get("datum_latched"),
        "c5": result["final_c5_preflight"],
    }


def run(args):
    raw, manifests = read_runs(args.runs, CASES, "ocm-device-clock-bounds")
    rows = {case: {arm: episode_summary(episode) for arm, episode in arms.items()} for case, arms in raw.items()}
    old = load(args.baseline)
    repeated = load(args.reproduced)
    regression = normalized(old) == normalized(repeated)
    all_trials = [(arm, trial) for arms in rows.values() for arm, trial in arms.items()]
    stopped = [(arm, row) for arm, row in all_trials if arm in STOP_CASES]
    completed = [row for arm, row in all_trials if arm not in STOP_CASES]
    switched = [(arm, row) for arm, row in all_trials if arm in BACKUP_CASES]
    local = rows["center_step"]["raw_local"]
    lost = [row for arm, row in stopped if arm == "witness_sync_loss"]
    jumped = [row for arm, row in stopped if arm == "witness_jump"]
    checks = {
        "refactored_shared_clock_path_reproduces_prior_episode": regression,
        "accepted_clock_intervals_cover_every_used_physical_frame": all(
            row["causal_interval_for_every_command"] for _, row in all_trials
        ),
        "mapped_and_fallback_trials_complete_original_stations": all(
            row["terminal"] == "STATIONS_COMPLETE" and row["stations_mm"] == [1000 * x for x in STATIONS_M]
            for row in completed
        ),
        "primary_clock_jump_and_queue_burst_switch_to_backup": all(
            row["motion_switches"] == 1 and row["motion_views_after_fault"].keys() == {BACKUP}
            and row["primary_issues_after_fault"].keys() == {BACKUP_CASES[arm]} for arm, row in switched
        ),
        "reordered_arrivals_do_not_replace_newest_eligible_capture": (
            rows["center_step"]["reordered"]["primary_packet_reorder_windows"] > 0
        ),
        "uncorrected_device_times_cannot_create_initial_datum": local["terminal"] == "WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE"
        and not local["datum_latched"] and not local["motion_views"]
        and local["last_stream_frames"][WITNESS]["issue"] == "CAPTURE_OUTSIDE_DELIVERY_BOUND",
        "independent_witness_lost_after_clock_validity_expires": all(
            row["terminal"] == "WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE"
            and row["last_stream_frames"][WITNESS]["issue"] == "CLOCK_SYNC_EXPIRED"
            and row["last_stream_frames"][WITNESS]["sync_age_s"] > SYNC_TTL_S
            and row["last_time_s"] > row["first_injected_fault_s"] for row in lost
        ),
        "witness_clock_jump_stops_before_next_command": all(
            row["terminal"] == "WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE"
            and row["last_stream_frames"][WITNESS]["issue"] == "CLOCK_OFFSET_DISCONTINUITY"
            and row["last_time_s"] == row["first_injected_fault_s"] for row in jumped
        ),
        "air_floor_contact_grasp_and_c5_unchanged": all(
            row["minimum_physics_gap_mm"] > 1000 * HARD_FLOOR_M and row["no_contact_or_grasp_loss"]
            and row["c5"]["result"] == "BLOCKED" and row["c5"]["insert_commands"] == 0 for _, row in all_trials
        ),
    }
    ocm.as_json(args.out, {
        "checks": checks, "cases": rows, "manifests": manifests,
        "shared_clock_regression": {
            "without_render_wall_time": regression,
            "original_sha256": ocm.sha(args.baseline.read_bytes()),
            "reproduced_sha256": ocm.sha(args.reproduced.read_bytes()),
        },
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    })
    if not all(checks.values()):
        raise SystemExit(f"clock checks failed: {[key for key, passed in checks.items() if not passed]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("runs", "baseline", "reproduced", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
