#!/usr/bin/env python3
"""Audit witness coverage, startup faults and the frozen approach controls."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_fixture_reference import CASES, base_pose_error
from ocm_preinsert_approach import HARD_FLOOR_M, STATIONS_M
from ocm_view_handover import BACKUP, PRIMARY


def load(path):
    return json.loads(path.read_bytes())


def read_campaign(directory, phase, case, expected):
    manifest = load(directory / "manifest.json")
    if manifest["phase"] != phase or manifest["case"] != case:
        raise ValueError(f"wrong campaign at {directory}")
    if set(manifest["artifacts"]) != {f"{name}.json" for name in expected}:
        raise ValueError(f"incomplete campaign at {directory}")
    rows = {}
    for name, digest in manifest["artifacts"].items():
        path = directory / name
        if ocm.sha(path.read_bytes()) != digest:
            raise ValueError(f"checksum mismatch: {path}")
        rows[path.stem] = load(path)
    return manifest, rows


def screen_result(campaign):
    stations = campaign["stations"]
    if [row["station_mm"] for row in stations] != [height * 1000 for height in STATIONS_M]:
        raise ValueError("screen did not reach all four stations")
    metrics = {}
    for view in stations[0]["views"]:
        fits = [row["views"][view]["fixture_truth_error"] for row in stations if row["views"][view]["valid"]]
        metrics[view] = {
            "usable_stations": len(fits),
            "max_truth_error_mm": max((fit["translation_mm"] for fit in fits), default=None),
            "max_truth_error_deg": max((fit["rotation_deg"] for fit in fits), default=None),
        }
    selected = min(metrics, key=lambda view: (
        -metrics[view]["usable_stations"],
        metrics[view]["max_truth_error_mm"] if metrics[view]["usable_stations"] else float("inf"),
        view,
    ))
    return {"selected": selected, "metrics": metrics}


def strip_timing(data):
    if isinstance(data, dict):
        return {key: strip_timing(value) for key, value in data.items() if key != "render_estimate_ms"}
    if isinstance(data, list):
        return [strip_timing(value) for value in data]
    return data


def main_regression(main, frozen):
    manifest = load(main / "manifest.json")
    if manifest["cases"] != ["center_step"] or len(manifest["artifacts"]) != 4:
        raise ValueError("missing four-run nominal approach regression on main")
    artifacts = {}
    for name, digest in manifest["artifacts"].items():
        path = main / name
        if ocm.sha(path.read_bytes()) != digest:
            raise ValueError(f"invalid main artifact: {name}")
        original = frozen / name
        artifacts[path.stem] = {
            "actual_main_sha256": digest,
            "frozen_sha256": ocm.sha(original.read_bytes()),
            "matches_except_observer_wall_time": strip_timing(load(path)) == strip_timing(load(original)),
        }
    return {"actual_main": manifest["base_git_head"], "manifest": manifest, "cases": artifacts}


def gap_mm(record, rim_mm):
    return 1000 * leveling.bottom_z_m(np.asarray(record["truth"]["T_S_O_truth"])) - rim_mm


def observe_error(record):
    observation, truth = record["observation"], record["truth"]
    true_fixture = np.asarray(truth["T_B_O_truth"]) @ np.linalg.inv(np.asarray(truth["T_S_O_truth"]))
    witness = observation["independent_witness"]
    return {
        "control": base_pose_error(true_fixture, np.asarray(observation["T_B_S"])) if observation["valid"] else None,
        "relative": base_pose_error(np.asarray(truth["T_S_O_truth"]), np.asarray(observation["T_S_O"]))
        if observation["valid"] else None,
        "witness": base_pose_error(true_fixture, np.asarray(witness["T_B_S_witness"])) if witness["valid"] else None,
    }


def summarize(row):
    result = row["result"]
    records = result["records"]
    audited = [record for record in records if "independent_witness" in record["observation"]]
    actuated = [records[window["input_record_index"]] for window in result["windows"]]
    active_obs = [record["observation"] for record in actuated if record["observation"].get("handover_active")]
    final = records[-1]
    last_obs = final["observation"]
    errors = [observe_error(record) for record in audited]
    stop_issue = ocm.data_quality(last_obs)
    return {
        "terminal": result["terminal"], "windows": len(result["windows"]),
        "stations_mm": [row["target_gap_mm"] for row in result["stations"]],
        "active_control_views": dict(Counter(obs["tray_view"] for obs in active_obs)),
        "guarded_windows": sum(obs["witness_gate_enforced"] for obs in active_obs),
        "min_air_gap_mm": result["minimum_physics_gap_mm"],
        "last_air_gap_mm": gap_mm(final, result["fixture_top_mm"]),
        "last_time_s": final["truth"]["t_s"],
        "reference_latched": last_obs.get("datum_latched"),
        "last_witness_residuals": last_obs.get("witness_residuals"),
        "max_control_base_error_mm": max((row["control"]["translation_mm"] for row in errors
                                          if row["control"] is not None), default=None),
        "max_relative_pose_translation_error_mm": max((row["relative"]["translation_mm"] for row in errors
                                                       if row["relative"] is not None), default=None),
        "max_witness_base_error_mm": max((row["witness"]["translation_mm"] for row in errors
                                          if row["witness"] is not None), default=None),
        "valid_witness_frames": sum(record["observation"]["independent_witness"]["valid"] for record in audited),
        "audited_frames": len(audited),
        "no_contact_or_grasp_loss": result["terminal"] != "CONTACT_OR_GRASP_LOSS" and all(
            rec["truth"]["grasp_bilateral"] and not any(rec["truth"]["tray_contacts"].get(body)
                                                       for body in ("slot_plate", "world")) for rec in records
        ),
        "input_frames_and_elapsed_time_checked": all(
            ocm.data_quality(rec["observation"]) is None and rec["observation"]["source"] == ocm.VISION
            and rec["truth"]["t_s"] == rec["observation"]["stamp_s"]
            and rec["observation"]["tray_view"] == rec["observation"]["slot_view"]
            and (not rec["observation"].get("witness_gate_enforced")
                 or rec["observation"]["independent_witness"]["valid"])
            for rec in actuated
        ) and np.isclose(records[0]["truth"]["t_s"] + sum(window["elapsed_s"] for window in result["windows"]),
                         final["truth"]["t_s"], atol=1e-8, rtol=0)
        and (stop_issue is None or all(window["input_record_index"] != len(records) - 1
                                       for window in result["windows"])),
        "c5": result["final_c5_preflight"],
    }


def compare_clean_baseline(raw, baseline):
    result = {}
    for case, arms in raw.items():
        earlier = load(baseline / f"{case}.json")
        clean = arms["clean"]
        measured = [clean["result"]["records"][station["record_index"]]["truth"]
                    for station in clean["result"]["stations"]]
        result[case] = clean["physics_sha256"] == earlier["physics_sha256"] and measured == [
            station["truth"] for station in earlier["stations"]
        ]
    return result


def run(args):
    screen, development = read_campaign(args.screen, "screen", "center_step", ("screen",))
    selection = screen_result(development["screen"])
    if not args.confirm:
        print(selection["selected"])
        return
    manifests, raw, rows = {}, {}, {}
    for case, types in CASES.items():
        manifest, episodes = read_campaign(args.confirm / case, "confirm", case, types)
        if manifest["witness"] != selection["selected"] or manifest["source_sha256"] != screen["source_sha256"]:
            raise ValueError(f"incorrect frozen witness configuration: {case}")
        manifests[case] = manifest
        raw[case] = episodes
        rows[case] = {arm: summarize(episode) for arm, episode in episodes.items()}
    baseline = compare_clean_baseline(raw, args.baseline)
    main = main_regression(args.main, args.frozen)
    all_rows = [row for arms in rows.values() for row in arms.values()]
    clean_or_healthy = [arms[arm] for arms in rows.values() for arm in ("clean", "primary_loss", "small_shared")
                       if arm in arms]
    startup_stops = [arms["shared_guarded"] for arms in rows.values()]
    controls = [arms["shared_legacy"] for arms in rows.values() if "shared_legacy" in arms]
    correlated = rows["center_step"]["all_biased"]
    loss = rows["center_step"]["witness_loss"]
    positive_handover = rows["y_pos"]["primary_loss"]
    checks = {
        "actual_main_approach_regression": all(row["matches_except_observer_wall_time"]
                                               for row in main["cases"].values()),
        "clean_routes_preserve_three_frozen_station_trajectories": all(baseline.values()),
        "guarded_healthy_paths_reach_every_station": all(
            row["terminal"] == "STATIONS_COMPLETE" and row["guarded_windows"] > 0
            and row["stations_mm"] == [height * 1000 for height in STATIONS_M]
            and row["valid_witness_frames"] == row["audited_frames"] for row in clean_or_healthy
        ),
        "primary_loss_keeps_good_witness_and_uses_backup": positive_handover["terminal"] == "STATIONS_COMPLETE"
        and positive_handover["active_control_views"].get(BACKUP, 0) > 0
        and set(positive_handover["active_control_views"]) == {PRIMARY, BACKUP},
        "prior_paired_guard_accepts_shared_bias": all(
            row["terminal"] == "STATIONS_COMPLETE" and row["guarded_windows"] == 0
            and row["max_control_base_error_mm"] >= 2.5 for row in controls
        ),
        "independent_witness_blocks_shared_bias_before_latching": all(
            row["terminal"] == "INDEPENDENT_FIXTURE_REFERENCE_MISMATCH"
            and not row["reference_latched"] and not row["active_control_views"]
            and row["stations_mm"] == [80.0] and row["valid_witness_frames"] == 1 for row in startup_stops
        ),
        "correlated_bias_can_still_pass_all_vision_gates": correlated["terminal"] == "STATIONS_COMPLETE"
        and correlated["max_control_base_error_mm"] >= 2.5 and correlated["max_witness_base_error_mm"] >= 2.5,
        "losing_witness_stops_during_descent": loss["terminal"] == "INDEPENDENT_FIXTURE_REFERENCE_UNAVAILABLE"
        and 40 < loss["last_air_gap_mm"] < 60,
        "every_command_uses_an_auditable_fresh_source": all(row["input_frames_and_elapsed_time_checked"]
                                                           for row in all_rows),
        "positive_air_floor_no_contact_and_original_c5_block": all(
            row["min_air_gap_mm"] > HARD_FLOOR_M * 1000 and row["no_contact_or_grasp_loss"]
            and row["c5"]["result"] == "BLOCKED" and row["c5"]["insert_commands"] == 0 for row in all_rows
        ),
    }
    ocm.as_json(args.out, {
        "selection": selection, "screen_manifest": screen, "confirmation_manifests": manifests,
        "cases": rows, "checks": checks, "frozen_clean_routes": baseline, "actual_main_approach_regression": main,
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    })
    if not all(checks.values()):
        raise SystemExit(f"fixture witness checks failed: {[key for key, passed in checks.items() if not passed]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--screen", type=Path, required=True)
    for name in ("confirm", "main", "frozen", "baseline", "out"):
        parser.add_argument("--" + name, type=Path)
    args = parser.parse_args()
    if args.confirm and not all((args.main, args.frozen, args.baseline, args.out)):
        parser.error("confirmation requires main, frozen and baseline artifacts, plus an output path")
    run(args)


if __name__ == "__main__":
    main()
