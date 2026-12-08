#!/usr/bin/env python3
"""Align a reproduced C5 seat trace with first floor and rim contact."""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import gzip
import json
import math
from pathlib import Path
from statistics import median

import numpy as np

from gsh_c5 import TRACE_COLUMNS, TRACE_NAME, TRACE_PHASES, _sha, _write
from dtc_crm_mujoco_c4c5 import POCKET_FLOOR, SLOT_X, SLOT_Y


@dataclass(frozen=True)
class Sample:
    time_s: float
    phase: str
    floor: bool
    rim: bool
    ee: tuple[float, ...]
    tray: tuple[float, ...]
    relative: tuple[float, ...]
    quaternion: tuple[float, ...]
    ee_quaternion: tuple[float, ...]

    @property
    def relative_xy_world(self):
        return self.tray[0] - self.ee[0], self.tray[1] - self.ee[1]


def _read_trace(path):
    samples = []
    with gzip.open(path, "rt", encoding="utf-8", newline="") as stream:
        rows = csv.reader(stream)
        if tuple(next(rows, ())) != TRACE_COLUMNS:
            raise ValueError(f"{path}: unexpected trace columns")
        for raw in rows:
            if len(raw) != len(TRACE_COLUMNS):
                raise ValueError(f"{path}: invalid trace field count")
            time_s = float(raw[0])
            phase, floor, rim = raw[1:4]
            values = tuple(map(float, raw[4:]))
            if (phase not in TRACE_PHASES or floor not in ("0", "1") or rim not in ("0", "1")
                    or not all(map(math.isfinite, (time_s, *values)))):
                raise ValueError(f"{path}: invalid trace sample")
            if samples and not math.isclose(time_s - samples[-1].time_s, 0.001, abs_tol=1e-8):
                raise ValueError(f"{path}: missing or duplicate physics step")
            samples.append(Sample(
                time_s, phase, floor == "1", rim == "1",
                values[:3], values[3:6], values[6:9], values[9:13], values[13:17],
            ))
    if not samples:
        raise ValueError(f"{path}: empty trace")
    return samples


def _angle_between(first, second):
    dot = sum(a * b for a, b in zip(first, second))
    norm = math.hypot(*first) * math.hypot(*second)
    return math.degrees(2 * math.acos(min(1.0, abs(dot / norm))))


def _rotate(quaternion, vector):
    w, *axis = np.asarray(quaternion) / math.hypot(*quaternion)
    cross = 2 * np.cross(axis, vector)
    return vector + w * cross + np.cross(axis, cross)


def _pose_terms(start, end):
    initial_local = np.asarray(start.relative)
    local_delta = np.asarray(end.relative) - initial_local
    grasp_term = _rotate(end.ee_quaternion, local_delta)
    rotation_term = _rotate(end.ee_quaternion, initial_local) - _rotate(start.ee_quaternion, initial_local)
    ee_term = np.asarray(end.ee) - np.asarray(start.ee)
    tray_delta = np.asarray(end.tray) - np.asarray(start.tray)
    if not np.allclose(ee_term + rotation_term + grasp_term, tray_delta, rtol=0, atol=1e-8):
        raise ValueError("world tray displacement does not match the pose decomposition")
    return tray_delta, ee_term, rotation_term, grasp_term


def _pose_change(start, end):
    _, ee_term, rotation_term, grasp_term = _pose_terms(start, end)
    return {
        "local_translation_mm": 1000 * math.dist(start.relative, end.relative),
        "world_xy_translation_mm": 1000 * math.dist(start.relative_xy_world, end.relative_xy_world),
        "rotation_deg": _angle_between(start.quaternion, end.quaternion),
        "ee_rotation_deg": _angle_between(start.ee_quaternion, end.ee_quaternion),
        "ee_translation_xy_mm": 1000 * math.hypot(*ee_term[:2]),
        "ee_rotation_contribution_xy_mm": 1000 * math.hypot(*rotation_term[:2]),
        "relative_translation_contribution_xy_mm": 1000 * math.hypot(*grasp_term[:2]),
    }


def _at(sample, pocket_x):
    return {
        "time_s": sample.time_s,
        "tray_lateral_error_mm": 1000 * math.hypot(sample.tray[0] - pocket_x, sample.tray[1] - SLOT_Y),
        "tray_height_above_floor_mm": 1000 * (sample.tray[2] - POCKET_FLOOR),
    }


def _verify_contacts(samples, result):
    for phase in TRACE_PHASES:
        for kind in ("floor", "rim"):
            times = [row.time_s for row in samples if row.phase == phase and getattr(row, kind)]
            observed = {"steps": len(times), "first_time_s": times[0]} if times else None
            if observed != result["pocket_contact_by_phase"].get(phase, {}).get(kind):
                raise ValueError(f"{result['case']['id']}: {phase} {kind} does not match contact log")


def _analyze_case(result, trace, pocket_x):
    samples = _read_trace(trace)
    _verify_contacts(samples, result)
    groups = {phase: [row for row in samples if row.phase == phase] for phase in TRACE_PHASES}
    if not all(groups.values()):
        raise ValueError(f"{result['case']['id']}: replay did not reach verification")
    carry = groups["transport_settle"][-1]
    pre = groups["pre_insertion"][-1]
    final = groups["verify_seat"][-1]
    rim = next((row for row in samples if row.rim), None)
    floor = next((row for row in samples if row.floor), None)
    if rim is None or floor is None:
        raise ValueError(f"{result['case']['id']}: expected both contacts in replay")
    first = min((rim, floor), key=lambda row: row.time_s)
    last_clear = next(row for row in reversed(samples) if row.time_s < first.time_s)
    return {
        "id": result["case"]["id"],
        "trace_sha256": _sha(trace),
        "sample_count": len(samples),
        "checkpoints": {
            "carry_end": _at(carry, pocket_x),
            "pre_insertion_end": _at(pre, pocket_x),
            "last_clear_sample": _at(last_clear, pocket_x),
            "first_rim": _at(rim, pocket_x),
            "first_floor": _at(floor, pocket_x),
            "verification_end": _at(final, pocket_x),
        },
        "rim_to_floor_ms": round(1000 * (floor.time_s - rim.time_s), 3),
        "relative_pose_change": {
            "carry_end_to_pre_insertion_end": _pose_change(carry, pre),
            "pre_insertion_end_to_last_clear_sample": _pose_change(pre, last_clear),
            "pre_insertion_end_to_first_rim": _pose_change(pre, rim),
            "first_contact_to_verification_end": _pose_change(first, final),
        },
    }


def _stats(values):
    return {"min": min(values), "median": median(values), "max": max(values)}


def analyze(directory, baseline_path):
    protocol = json.loads((directory / "c5-protocol.json").read_text(encoding="utf-8"))
    report = json.loads((directory / "c5-report.json").read_text(encoding="utf-8"))
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    if _sha(directory / "c5-protocol.json") != report["protocol_sha256"]:
        raise ValueError("trace replay protocol digest mismatch")
    if _sha(baseline_path) != protocol["baseline_c5_report_sha256"]:
        raise ValueError("baseline digest mismatch")
    if not protocol.get("pocket_trace") or not report["results"] or report["results"] != baseline["results"]:
        raise ValueError("trace replay must reproduce every original result")
    pocket_x = SLOT_X + protocol.get("fixture_x_offset_mm", 0.0) / 1000
    cases = [
        _analyze_case(result, directory / "episodes" / result["case"]["id"] / TRACE_NAME, pocket_x)
        for result in report["results"]
    ]
    first = cases[0]
    return {
        "scope": "Per-step read-only observation in the local simulated link6 tool frame",
        "decomposition": (
            "World tray displacement equals tool translation, plus tool rotation acting on the "
            "initial relative position, plus relative position change rotated by the final tool pose. "
            "The reported XY magnitudes are vector norms."
        ),
        "baseline_sha256": _sha(baseline_path),
        "replay_protocol_sha256": report["protocol_sha256"],
        "exact_case_replays": len(cases),
        "physics_samples": sum(row["sample_count"] for row in cases),
        "rim_before_floor_cases": sum(row["rim_to_floor_ms"] > 0 for row in cases),
        "rim_to_floor_ms": _stats([row["rim_to_floor_ms"] for row in cases]),
        "relative_pose_change": {
            window: {
                metric: _stats([row["relative_pose_change"][window][metric] for row in cases])
                for metric in changes
            }
            for window, changes in first["relative_pose_change"].items()
        },
        "tray_xy_error_by_checkpoint_mm": {
            checkpoint: _stats([row["checkpoints"][checkpoint]["tray_lateral_error_mm"] for row in cases])
            for checkpoint in first["checkpoints"]
        },
        "cases": cases,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--baseline", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.run_dir, args.baseline)
    _write(args.out, result)
    print(json.dumps({key: value for key, value in result.items() if key != "cases"}, indent=2))


if __name__ == "__main__":
    main()
