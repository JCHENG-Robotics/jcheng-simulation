#!/usr/bin/env python3
"""Score OCM attitude experiments and evaluate a held-out clearance envelope."""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

import ocm_mujoco as ocm
from ocm_leveling import (
    BACKOFF_CONFIRM_CASES, BACKOFF_FOUND_CASES, CALIBRATION_CASES, EMPIRICAL_PAD_MM,
    HOLDOUT_CASES, PROBES_DEG, tilt_deg,
)


def load_run(root, directory, case, policies):
    folder = root / directory
    manifest_path = folder / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    safety = manifest["process"]
    if safety["in_process_backend"] != "MUJOCO" or not safety["owned_cli"] or any(
        safety[key] for key in ("hardware_access", "hardware_drivers_loaded", "production_control",
                               "real_motion_authority")
    ):
        raise ValueError(f"unexpected execution scope: {directory}")
    expected = {f"{case}-{policy}.json" for policy in policies}
    if set(manifest["artifacts"]) != expected:
        raise ValueError(f"incomplete batch: {directory}")
    records = {}
    for policy in policies:
        file = folder / f"{case}-{policy}.json"
        raw = file.read_bytes()
        if ocm.sha(raw) != manifest["artifacts"][file.name]:
            raise ValueError(f"invalid trial digest: {file}")
        record = json.loads(raw)
        result = record["result"]
        if result["c5_preflight"]["insert_commands"] != 0:
            raise ValueError(f"unexpected insertion command: {file}")
        for action in result["commands"]:
            if action["source"] != ocm.VISION or np.linalg.norm(action["tilt_request_deg"]) > 0.55 + 1e-9:
                raise ValueError(f"unexpected attitude command: {file}")
        if len(result["commands"]) > manifest["bounds"]["ticks"]:
            raise ValueError(f"attitude window exceeded: {file}")
        records[policy] = record
    lineage = {"revision": manifest["base_git_head"], "engine": manifest["engine"],
               "manifest_sha256": ocm.sha(manifest_path.read_bytes()), "artifacts": manifest["artifacts"]}
    return records, lineage


def geometry(item):
    matrix = np.asarray(item["truth"]["T_S_O_truth"])
    nominal = ocm.insertion_clearance_m(matrix) * 1000
    tilt = tilt_deg(matrix[:3, :3])
    observation = item["observation"]
    result = {"truth_clearance_mm": nominal.tolist(), "truth_tilt_deg": tilt.tolist(),
              "truth_tilt_norm_deg": float(np.linalg.norm(tilt)), "xy_mm": item["truth"]["xy_error_mm"]}
    if ocm.data_quality(observation) is None:
        estimated = np.asarray(observation["T_S_O"])
        estimated_clearance = ocm.insertion_clearance_m(estimated) * 1000
        result["clearance_estimate_mm"] = estimated_clearance.tolist()
        result["clearance_overstatement_mm"] = (estimated_clearance - nominal).tolist()
    return result


def flange_delta_deg(a, b):
    S = (
        np.asarray(a["truth"]["T_B_O_truth"]) @ np.linalg.inv(np.asarray(a["truth"]["T_S_O_truth"]))
    )[:3, :3]
    first = np.asarray(a["truth"]["T_B_E"])[:3, :3]
    second = np.asarray(b["truth"]["T_B_E"])[:3, :3]
    delta = S.T @ second @ first.T @ S
    skew = (delta - delta.T) / 2
    rotated = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    sine = np.linalg.norm(rotated)
    if sine < 1e-12:
        return np.zeros(3)
    angle = math.atan2(sine, (np.trace(delta) - 1) / 2)
    return np.degrees(rotated * angle / sine)


def check_matched(case, a, b):
    if any(a[field] != b[field] for field in ("physics_sha256", "scene_sha256", "mapping_sha256")):
        raise ValueError(f"mismatched pair: {case}")
    if a["result"]["records"][0]["truth"] != b["result"]["records"][0]["truth"]:
        raise ValueError(f"mismatched paired initial state: {case}")


def endpoint_summary(trial, measured):
    result = trial["result"]
    return {
        "initial": measured[0], "final": measured[-1],
        "window_s": result["records"][-1]["truth"]["t_s"] - result["records"][0]["truth"]["t_s"],
        "terminal": result["terminal"],
        "command_count": sum(cmd["moving"] for cmd in result["commands"]),
        "command_scale_counts": dict(Counter(str(cmd.get("request_scale", 1.0))
                                              for cmd in result["commands"] if cmd["moving"])),
        "post_level_d": result["post_level_d"], "c5_preflight": result["c5_preflight"],
        "transport_level_d": result["transport"]["c4_levels"]["D"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--include-backoff", action="store_true")
    args = parser.parse_args()

    lineage, probes, endpoints, by_case = {}, {}, {}, {}
    for policy, request in PROBES_DEG.items():
        key = f"probe-{policy}"
        rows, lineage[key] = load_run(args.runs, key, "center_step", (policy,))
        result = rows[policy]["result"]
        initial, final = result["records"][0], result["records"][-1]
        a, b = geometry(initial), geometry(final)
        delta = np.array(b["truth_tilt_deg"]) - a["truth_tilt_deg"]
        probes[policy] = {
            "slot_tilt_request_deg": request,
            "flange_rotation_delta_deg": flange_delta_deg(initial, final).tolist(),
            "tray_tilt_delta_deg": delta.tolist(), "initial": a, "final": b,
            "window_s": final["truth"]["t_s"] - initial["truth"]["t_s"],
            "performed": any(cmd["moving"] for cmd in result["commands"]),
            "terminal": result["terminal"],
        }

    for case in (*CALIBRATION_CASES, *HOLDOUT_CASES):
        key = f"paired-{case}"
        rows, lineage[key] = load_run(args.runs, key, case, ("hold", "level"))
        check_matched(case, rows["hold"], rows["level"])
        endpoints[case], by_case[case] = {}, []
        for policy, trial in rows.items():
            result = trial["result"]
            records = [geometry(item) for item in result["records"]]
            by_case[case].extend(record["clearance_overstatement_mm"] for record in records
                                 if "clearance_overstatement_mm" in record)
            endpoints[case][policy] = endpoint_summary(trial, records)

    def errors(cases):
        return np.asarray([sample for case in cases for sample in by_case[case]])

    train = errors(CALIBRATION_CASES)
    unseen = errors(HOLDOUT_CASES)
    reserve = np.maximum(train.max(axis=0), 0) + EMPIRICAL_PAD_MM
    outside = np.any(unseen > reserve, axis=1)
    for arms in endpoints.values():
        for row in arms.values():
            if "clearance_estimate_mm" in row["final"]:
                row["final"]["empirical_lower_clearance_mm"] = (
                    np.asarray(row["final"]["clearance_estimate_mm"]) - reserve
                ).tolist()

    refinements = {}
    if args.include_backoff:
        for case in (*BACKOFF_FOUND_CASES, *BACKOFF_CONFIRM_CASES):
            key = f"refinement-{case}-backoff"
            candidate, lineage[key] = load_run(args.runs, key, case, ("backoff",))
            if case in BACKOFF_FOUND_CASES:
                base, _ = load_run(args.runs, f"paired-{case}", case, ("hold", "level"))
                split = "failure-reproduction"
            else:
                key = f"refinement-{case}-level"
                base, lineage[key] = load_run(args.runs, key, case, ("level",))
                split = "new-scenario"
            check_matched(case, base["level"], candidate["backoff"])
            refinements[case] = {"split": split}
            for mode, trial in (("level", base["level"]), ("backoff", candidate["backoff"])):
                rows = [geometry(item) for item in trial["result"]["records"]]
                refinements[case][mode] = endpoint_summary(trial, rows)
                final = refinements[case][mode]["final"]
                if "clearance_estimate_mm" in final:
                    final["empirical_lower_clearance_mm"] = (
                        np.asarray(final["clearance_estimate_mm"]) - reserve
                    ).tolist()
    matrix = {
        name: ((np.asarray(probes[f"{name}_plus"]["tray_tilt_delta_deg"]) -
                probes[f"{name}_minus"]["tray_tilt_delta_deg"]) / 1.10).tolist()
        for name in ("x", "y")
        if all(probes[f"{name}_{direction}"]["performed"] for direction in ("plus", "minus"))
    }
    ocm.as_json(args.out, {
        "signed_tray_response_per_requested_degree_columns": matrix,
        "probes": probes, "paired": endpoints, "refinement": refinements, "lineage": lineage,
        "clearance_envelope_diagnostic": {
            "axis_order": ["slot_x", "slot_y"], "calibration_cases": CALIBRATION_CASES,
            "holdout_cases": HOLDOUT_CASES, "calibration_observations": len(train),
            "heldout_observations": len(unseen), "empirical_pad_mm": EMPIRICAL_PAD_MM,
            "calibration_max_overstatement_mm": train.max(axis=0).tolist(),
            "heldout_max_overstatement_mm": unseen.max(axis=0).tolist(),
            "tentative_reserve_mm": reserve.tolist(), "heldout_exceedances": int(outside.sum()),
            "scope": "Frame-truth residuals from deterministic models, with correlated observations per case.",
        },
    })


if __name__ == "__main__":
    main()
