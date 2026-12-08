#!/usr/bin/env python3
"""Audit OCM approach artifacts and compare the independent truth and RGB-D channels."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np

import ocm_leveling as leveling
import ocm_mujoco as ocm
from ocm_preinsert_approach import CASES, FAULT_STATION_M, HARD_FLOOR_M, STATION_TOL_M


def load(path):
    return json.loads(path.read_text())


def measurement(record, rim_mm):
    truth, obs = record["truth"], record["observation"]
    pose = np.asarray(truth["T_S_O_truth"])
    clearance = 1000 * ocm.insertion_clearance_m(pose)
    point = {
        "t_s": truth["t_s"], "truth_gap_mm": 1000 * leveling.bottom_z_m(pose) - rim_mm,
        "truth_clearance_mm": clearance.tolist(),
        "xy_mm": truth["xy_error_mm"],
        "tilt_deg": float(np.linalg.norm(leveling.tilt_deg(pose[:3, :3]))),
        "bilateral": truth["grasp_bilateral"],
        "fixture_or_world_contact": any(
            truth["tray_contacts"].get(name, 0) for name in ("slot_plate", "world")
        ),
        "vision_issue": ocm.data_quality(obs),
    }
    if point["vision_issue"] is None:
        if obs["tray_view"] != obs["slot_view"] or obs["source"] != ocm.VISION:
            raise ValueError("approach sample did not use same-camera RGB-D")
        pose_obs = np.asarray(obs["T_S_O"])
        estimate = 1000 * ocm.insertion_clearance_m(pose_obs)
        gap = 1000 * leveling.bottom_z_m(pose_obs) - rim_mm
        point.update(
            view=obs["tray_view"], estimated_gap_mm=gap,
            z_overstatement_mm=gap - point["truth_gap_mm"],
            clearance_overstatement_mm=(estimate - clearance).tolist(),
            nominal_clearance_mm=estimate.tolist(),
            original_reserve_mm=1000 * obs["uncertainty_m"],
            original_clearance_mm=(estimate - 1000 * obs["uncertainty_m"]).tolist(),
        )
    return point


def episode(data, reserve):
    result = data["result"]
    points = [measurement(record, result["fixture_top_mm"]) for record in result["records"]]
    windows, prior = result["windows"], result["prior"]
    old_gate, gate = prior["c5_preflight"], result["final_c5_preflight"]
    moving = [window for window in windows if window["requested_down_mm"] > 0]
    if any(window["source"] != ocm.VISION
           or window["requested_down_mm"] > leveling.MAX_FLANGE_SHIFT_M * 1000
           or points[window["input_record_index"]]["vision_issue"] is not None
           for window in windows):
        raise ValueError("unbounded command or command based on invalid vision")
    valid = [point for point in points if point["vision_issue"] is None]
    clearance_error = np.array([point["clearance_overstatement_mm"] for point in valid])
    exceeded = (clearance_error > reserve).any(axis=1)
    any_contact_or_loss = any(not point["bilateral"] or point["fixture_or_world_contact"]
                              for point in points)
    return {
        "start": points[0], "end": points[-1],
        "stations": [{"target_gap_mm": row["target_gap_mm"], **points[row["record_index"]]}
                     for row in result["stations"]],
        "terminal": result["terminal"], "drive_windows": len(windows), "descent_windows": len(moving),
        "elapsed_s": points[-1]["t_s"] - points[0]["t_s"],
        "minimum_physics_gap_mm": result["minimum_physics_gap_mm"],
        "observations": len(points), "valid_observations": len(valid),
        "camera_counts": dict(Counter(point["view"] for point in valid)),
        "max_clearance_overstatement_mm": np.max(clearance_error, axis=0).tolist() if valid else None,
        "max_vertical_gap_overstatement_mm": max((point["z_overstatement_mm"] for point in valid), default=None),
        "max_absolute_vertical_gap_error_mm": max((abs(point["z_overstatement_mm"]) for point in valid),
                                                  default=None),
        "shadow_reserve_exceedances": int(exceeded.sum()),
        "contact_or_grasp_loss": any_contact_or_loss or result["terminal"] == "CONTACT_OR_GRASP_LOSS",
        "prior_c4_level_d": prior["transport"]["c4_levels"]["D"],
        "post_level_c4_level_d": prior["post_level_d"],
        "c5_start_reason": old_gate["reason"], "c5_end_reason": gate["reason"],
        "actual_c5_gate_blocked": old_gate["result"] == gate["result"] == "BLOCKED",
        "insert_commands": old_gate["insert_commands"] + gate["insert_commands"],
    }


def compare_cases(rows):
    paired = {}
    for case in ("center_step", "y_pos"):
        descent, hover = (rows[f"{case}-{arm}"] for arm in ("descent", "hover"))
        if descent["start"] != hover["start"] or not np.isclose(descent["elapsed_s"], hover["elapsed_s"]):
            raise ValueError(f"{case}: initial state or elapsed simulation time differs in matched comparison")
        paired[case] = {
            "elapsed_s": descent["elapsed_s"],
            "descent_minus_hover_xy_mm": descent["end"]["xy_mm"] - hover["end"]["xy_mm"],
            "descent_minus_hover_tilt_deg": descent["end"]["tilt_deg"] - hover["end"]["tilt_deg"],
        }
    return paired


def run(args):
    manifest = load(args.runs / "manifest.json")
    prior_envelope = load(args.prior)["clearance_envelope_diagnostic"]
    reserve = np.asarray(prior_envelope["tentative_reserve_mm"])
    expected = {f"{case}-{arm}.json" for case in CASES for arm in CASES[case]}
    if set(manifest["artifacts"]) != expected:
        raise ValueError("incomplete approach campaign")
    rows = {}
    for name, digest in manifest["artifacts"].items():
        path = args.runs / name
        if ocm.sha(path.read_bytes()) != digest:
            raise ValueError(f"artifact checksum mismatch: {name}")
        rows[path.stem] = episode(load(path), reserve)
    pairs = compare_cases(rows)

    drops = {}
    for case in pairs:
        drop = rows[f"{case}-occluded"]
        drops[case] = (
            drop["terminal"] == "MARKERS_UNAVAILABLE"
            and bool(drop["stations"])
            and drop["stations"][-1]["target_gap_mm"] == FAULT_STATION_M * 1000
            and drop["end"]["t_s"] == drop["stations"][-1]["t_s"]
        )
    clean_descents = [rows[f"{case}-descent"] for case in pairs]
    side_loss = rows["center_step-side_unavailable"]
    checks = {
        "positive_air_floor_all_episodes": all(row["minimum_physics_gap_mm"] > HARD_FLOOR_M * 1000
                                               for row in rows.values()),
        "no_contact_or_grasp_loss": all(not row["contact_or_grasp_loss"] for row in rows.values()),
        "zero_insert_and_c5_always_blocked": all(row["actual_c5_gate_blocked"] and row["insert_commands"] == 0
                                                for row in rows.values()),
        "both_clean_descents_reached_every_station": all(
            row["terminal"] == "STATIONS_COMPLETE" and all(
                abs(station["truth_gap_mm"] - station["target_gap_mm"]) <= STATION_TOL_M * 1000
                for station in row["stations"]
            ) for row in clean_descents
        ),
        "no_motion_after_injected_occlusion": all(drops.values()),
        "no_motion_without_the_only_usable_camera": (
            side_loss["terminal"] == "MARKERS_UNAVAILABLE" and side_loss["drive_windows"] == 0
        ),
        "both_failed_c4_controls_stopped_before_descent": all(
            rows[f"{case}-descent"]["terminal"] == "START_C4_LEVEL_D_NOT_MET"
            and rows[f"{case}-descent"]["drive_windows"] == 0 for case in ("x_neg_step", "held_friction_yaw")
        ),
    }
    ocm.as_json(args.out, {
        "manifest": manifest, "episodes": rows, "matched_comparisons": pairs,
        "diagnostic_only_previous_reserve_mm": reserve.tolist(),
        "previous_reserve_source_sha256": ocm.sha(args.prior.read_bytes()),
        "analyzer_source_sha256": ocm.sha(Path(__file__).read_bytes()),
        "checks": checks,
    })
    if not all(checks.values()):
        raise SystemExit(f"approach evidence checks failed: {[key for key, value in checks.items() if not value]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--prior", type=Path,
                        default=ocm.ROOT / "evidence/20261208_ocm_leveling/summary.json")
    parser.add_argument("--out", type=Path, required=True)
    run(parser.parse_args())


if __name__ == "__main__":
    main()
