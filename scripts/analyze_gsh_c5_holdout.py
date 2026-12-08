#!/usr/bin/env python3
"""Compare signed tray error across contact stages in a frozen C5 holdout."""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path

from analyze_gsh_c5_trace import SLOT_X, SLOT_Y, _pose_terms, _read_trace, _verify_contacts
from gsh_c5 import TRACE_NAME, TRACE_PHASES, _sha, _write


def _xy(sample, pocket_x):
    return [1000 * (sample.tray[0] - pocket_x), 1000 * (sample.tray[1] - SLOT_Y)]


def _checkpoints(samples):
    phase_end = {sample.phase: index for index, sample in enumerate(samples)}
    if set(phase_end) != set(TRACE_PHASES):
        raise ValueError("case did not record every phase through seat verification")
    rim = [index for index, sample in enumerate(samples) if sample.rim]
    floor = next((index for index, sample in enumerate(samples) if sample.floor), None)
    if not rim or floor is None or not phase_end["pre_insertion"] < rim[0] < floor:
        raise ValueError("case did not record rim contact before floor after the approach")
    end = phase_end["verify_seat"]
    if rim[-1] >= end or not samples[end].floor:
        raise ValueError("case did not clear the rim with floor support by verification")
    verify_tail = end - 100  # The trace parser verifies contiguous 1 ms samples.
    if verify_tail < 0 or samples[verify_tail].phase != "verify_seat":
        raise ValueError("case did not record the last 100 ms of seat verification")
    return {
        "carry_end": phase_end["transport_settle"],
        "approach_end": phase_end["pre_insertion"],
        "last_clear_before_first_rim": rim[0] - 1,
        "first_rim": rim[0],
        "first_floor": floor,
        "last_rim_exit": rim[-1] + 1,
        "seating_end": phase_end["seating"],
        "verification_minus_100_ms": verify_tail,
        "verification_end": end,
    }


def _analyze_case(result, trace_path, pocket_x):
    samples = _read_trace(trace_path)
    _verify_contacts(samples, result)
    checkpoints = _checkpoints(samples)
    positions = {}
    for name, index in checkpoints.items():
        sample = samples[index]
        xy = _xy(sample, pocket_x)
        positions[name] = {
            "time_s": sample.time_s, "phase": sample.phase, "xy_mm": xy,
            "lateral_error_mm": math.hypot(*xy), "floor": sample.floor, "rim": sample.rim,
        }
    end = positions["verification_end"]
    if not math.isclose(end["lateral_error_mm"], result["before_release"]["lateral_error_mm"],
                        rel_tol=0, abs_tol=1e-9):
        raise ValueError("verification trace does not match the pre-release seat record")
    changes = {}
    ordered = sorted(checkpoints, key=checkpoints.get)
    for first, last in zip(ordered, ordered[1:]):
        start, finish = samples[checkpoints[first]], samples[checkpoints[last]]
        tray, tool, rotation, relative = _pose_terms(start, finish)
        changes[f"{first}_to_{last}"] = {
            "tray_xy_mm": (1000 * tray[:2]).tolist(),
            "tool_translation_xy_mm": (1000 * tool[:2]).tolist(),
            "tool_rotation_xy_mm": (1000 * rotation[:2]).tolist(),
            "relative_translation_xy_mm": (1000 * relative[:2]).tolist(),
        }
    return {
        "case": result["case"], "outcome": result["outcome"], "sample_count": len(samples),
        "continuous_floor_after_last_rim_exit": all(s.floor for s in samples[checkpoints["last_rim_exit"]:]),
        "checkpoints": positions, "signed_displacement": changes,
    }


def _contrasts(cases, reference_y_mm):
    by_parameters = {(row["case"]["friction"], row["case"]["y_mm"]): row for row in cases}
    if len(by_parameters) != len(cases):
        raise ValueError("cohort must have one case per friction and Y combination")
    contrasts = []
    for (friction, y_mm), row in by_parameters.items():
        reference = by_parameters.get((friction, reference_y_mm))
        if reference is None:
            raise ValueError(f"friction {friction} has no reference Y case")
        if row is reference:
            continue
        contrasts.append({
            "case": row["case"]["id"], "reference": reference["case"]["id"], "friction": friction,
            "xy_difference_mm": {
                name: [value - base for value, base in
                       zip(pose["xy_mm"], reference["checkpoints"][name]["xy_mm"])]
                for name, pose in row["checkpoints"].items()
            },
        })
    return contrasts


def analyze(directory, manifest_digest, x_mm, reference_y_mm):
    manifest_path = directory / "holdout-verification.json"
    if _sha(manifest_path) != manifest_digest:
        raise ValueError("holdout manifest digest mismatch")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    inputs = {}

    def verified_path(name):
        path = directory / name
        record = {"sha256": _sha(path), "bytes": path.stat().st_size}
        if record != manifest["artifacts"].get(name):
            raise ValueError(f"{name}: digest or size does not match the holdout manifest")
        inputs[name] = record
        return path

    grid = json.loads(verified_path("c5-case-grid.json").read_text(encoding="utf-8"))
    protocol = json.loads(verified_path("c5-protocol.json").read_text(encoding="utf-8"))
    report = json.loads(verified_path("c5-report.json").read_text(encoding="utf-8"))
    if not (inputs["c5-case-grid.json"]["sha256"] == protocol["case_grid_sha256"]
            and inputs["c5-protocol.json"]["sha256"] == manifest["protocol_sha256"] == report["protocol_sha256"]
            and grid["cases"] == protocol["cases"] == [row["case"] for row in report["results"]]):
        raise ValueError("holdout inputs do not describe the same frozen case grid")
    if not math.isfinite(x_mm) or not math.isfinite(reference_y_mm):
        raise ValueError("X and reference Y must be finite")
    cohort = [row for row in report["results"] if row["case"]["x_mm"] == x_mm]
    if not cohort:
        raise ValueError(f"no cases match X = {x_mm}")
    pocket_x = SLOT_X + protocol.get("fixture_x_offset_mm", 0.0) / 1000
    cases = [
        _analyze_case(row, verified_path(f"episodes/{row['case']['id']}/{TRACE_NAME}"), pocket_x)
        for row in cohort
    ]
    return {
        "scope": "Read-only analysis of frozen MuJoCo traces through pre-release verification.",
        "source_manifest_sha256": manifest_digest, "x_mm": x_mm, "reference_y_mm": reference_y_mm,
        "subtraction": "World-axis tray position minus pocket center; contrasts subtract the same-friction reference.",
        "rim_exit": "First sample after the last active rim sample in the recorded trace.",
        "physics_samples": sum(row["sample_count"] for row in cases),
        "outcomes": dict(Counter(row["outcome"] for row in cases)),
        "cases": cases, "matched_y_contrasts": _contrasts(cases, reference_y_mm), "checked_files": inputs,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--manifest-sha256", required=True)
    parser.add_argument("--x-mm", type=float, required=True)
    parser.add_argument("--reference-y-mm", type=float, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.run_dir, args.manifest_sha256, args.x_mm, args.reference_y_mm)
    _write(args.out, result)
    print(json.dumps({"physics_samples": result["physics_samples"], "outcomes": result["outcomes"]}))


if __name__ == "__main__":
    main()
