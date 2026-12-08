"""Regression tests for the G2 evidence intake and frozen split."""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path

import pytest

from jcheng_simulation_robots.kic_observation_admission import ARTIFACTS, BUNDLE_SCHEMA, assess_bundle
from jcheng_simulation_robots.kic_observation_bundle import MEASUREMENT_SCHEMA, SELECTION_SCHEMA, STATE_SCHEMA

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
CLI = SCRIPTS / "kic_admit_observations.py"
BUILDER = SCRIPTS / "kic_build_observation_bundle.py"


@pytest.fixture
def bundle(tmp_path):
    artifacts = {}
    for name in ARTIFACTS:
        content = f"test artifact for {name}\n".encode()
        relative = f"{name}.txt"
        (tmp_path / relative).write_bytes(content)
        artifacts[name] = {"path": relative, "sha256": f"sha256:{hashlib.sha256(content).hexdigest()}"}

    observations = [
        {
            "observation_id": f"obs-{index}", "pose_group_id": f"pose-{index}",
            "independence_class": "independent", "quality_flags": [],
            "measurement_index": index, "timestamp_ns": index * 1_000_000 + 2_000,
            "robot_state_reference": {"index": index, "timestamp_ns": index * 1_000_000},
            "synchronization_uncertainty_ns": 1_000, "observed_position_m": [index / 50, 0.1, 0.2],
            "observed_orientation": {"xyzw": [0, 0, 0, 1]},
            "position_covariance_m2": 0.0005**2,
            "orientation_covariance_rad2": [[4e-6, 0, 0], [0, 1e-6, 0], [0, 0, 1e-6]],
        }
        for index in range(25)
    ]
    return {
        "schema": BUNDLE_SCHEMA, "dataset_id": "test-fixture",
        # This fixture exercises the structural branch. These bytes have no
        # independent acquisition provenance and aren't workflow evidence.
        "session": {
            "source_kind": "recorded", "session_id": "test-session", "robot_identity": "robot-id",
            "recorder_version": "test-version", "measurement_device": "external-fixture",
            "calibration_id": "fixture-cal", "calibration_revision": "r1", "frame_id": "external-frame",
            "clock_domain": "aligned-session-clock", "ground_truth_provenance": "fixture-provenance",
            "pairing_tolerance_ns": 3_000,
        },
        "artifacts": artifacts, "observations": observations,
        "split": {
            "fit": [f"obs-{index}" for index in range(20)],
            "held_out": [f"obs-{index}" for index in range(20, 25)],
        },
    }


def _run(manifest, *extra):
    return subprocess.run([sys.executable, str(CLI), str(manifest), *extra], capture_output=True, text=True)


def test_cli_freeze_survives_json_reformatting_but_detects_changes(bundle, tmp_path):
    manifest = tmp_path / "bundle.json"
    manifest.write_text(json.dumps(bundle), encoding="utf-8")
    completed = _run(manifest)
    assert completed.returncode == 0, completed.stderr
    result = json.loads(completed.stdout)
    assert result["intake_status"] == "PASS"
    assert result["eligible_split_counts"] == {"fit": 20, "held_out": 5}
    assert result["k2_acceptance"] == "NOT_EVALUATED"
    assert result["physical_calibration"] == "NO"
    frozen = result["freeze_sha256"]
    assert frozen.startswith("sha256:")
    manifest.write_text(json.dumps(bundle, indent=2, sort_keys=True), encoding="utf-8")
    assert _run(manifest, "--expect-freeze", frozen).returncode == 0
    bundle["split"]["fit"][0], bundle["split"]["held_out"][0] = "obs-20", "obs-0"
    manifest.write_text(json.dumps(bundle), encoding="utf-8")
    blocked = _run(manifest, "--expect-freeze", frozen)
    assert blocked.returncode == 1
    assert json.loads(blocked.stdout)["freeze_sha256"] is None
    assert "expected frozen SHA-256" in blocked.stdout


def test_overlapping_split_and_five_frames_do_not_make_five_holdouts(bundle, tmp_path):
    bundle["split"]["held_out"][0] = "obs-0"
    bundle["observations"][24]["pose_group_id"] = "pose-19"
    result = assess_bundle(bundle, tmp_path)
    assert result["intake_status"] == "BLOCKED"
    assert result["freeze_sha256"] is None
    assert result["eligible_split_counts"]["held_out"] == 4
    assert any("both fit and held_out" in item for item in result["blockers"])
    assert any("reused pose_group_id" in item for item in result["blockers"])


def test_equivalent_pose_encodings_cannot_cross_the_split(bundle, tmp_path):
    holdout = bundle["observations"][20]
    holdout["observed_position_m"] = bundle["observations"][0]["observed_position_m"]
    holdout["observed_orientation"] = {"matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}
    result = assess_bundle(bundle, tmp_path)
    assert result["intake_status"] == "BLOCKED"
    assert any("reused observed_pose" in item for item in result["blockers"])


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("independence_class", "model-derived", "classified as independent"),
    ("quality_flags", ["occlusion"], "quality_flags"),
    ("observed_orientation", {"xyzw": [0, 0, 0, 2]}, "unit norm"),
    ("observed_orientation", {"matrix": [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]}, "proper rotation"),
    ("position_covariance_m2", 0.00051**2, "standard 1σ limit"),
    ("orientation_covariance_rad2", [[1e-6, 2e-6, 0], [2e-6, 1e-6, 0], [0, 0, 1e-6]], "positive definite"),
    ("orientation_covariance_rad2", [[3e-6, 2e-6, 0], [2e-6, 3e-6, 0], [0, 0, 1e-6]], "standard 1σ limit"),
    ("synchronization_uncertainty_ns", 1_001, "pairing tolerance"),
    ("measurement_index", 0, "reused measurement_index"),
])
def test_invalid_observations_are_blocked(bundle, tmp_path, field, value, reason):
    bundle["observations"][20][field] = value
    result = assess_bundle(bundle, tmp_path)
    assert result["intake_status"] == "BLOCKED"
    assert result["eligible_split_counts"]["held_out"] == 4
    assert any(reason in item for item in result["blockers"])


def test_artifacts_must_be_intact_local_and_independent(bundle, tmp_path):
    (tmp_path / bundle["artifacts"]["motor_calibration"]["path"]).write_text("changed", encoding="utf-8")
    bundle["artifacts"]["recorder_manifest"]["path"] = str(tmp_path / "recorder_manifest.txt")
    bundle["artifacts"]["independent_measurements"] = bundle["artifacts"]["robot_states"]
    result = assess_bundle(bundle, tmp_path)
    assert result["intake_status"] == "BLOCKED"
    for reason in ("does not match", "relative", "identical content"):
        assert any(reason in item for item in result["blockers"])


def test_synthetic_source_is_blocked_even_with_complete_shape(bundle, tmp_path):
    bundle["session"]["source_kind"] = "synthetic"
    result = assess_bundle(bundle, tmp_path)
    assert result["intake_status"] == "BLOCKED"
    assert "session.source_kind: requires recorded evidence" in result["blockers"]


def test_symlink_outside_bundle_is_blocked(bundle, tmp_path):
    root = tmp_path / "bundle"
    root.mkdir()
    for name, reference in bundle["artifacts"].items():
        original = tmp_path / reference["path"]
        staged = root / reference["path"]
        if name == "robot_states":
            staged.symlink_to(original)
        else:
            staged.write_bytes(original.read_bytes())
    result = assess_bundle(bundle, root)
    assert result["intake_status"] == "BLOCKED"
    assert any("regular file inside the bundle directory" in item for item in result["blockers"])


@pytest.mark.parametrize("text", ['{"split": {}, "split": {}}', '{"value": NaN}', '{"value": 1e999}'])
def test_cli_refuses_ambiguous_or_nonfinite_json(tmp_path, text):
    manifest = tmp_path / "bundle.json"
    manifest.write_text(text, encoding="utf-8")
    assert _run(manifest).returncode == 2


def _save_export(tmp_path, artifacts, name, export):
    file = tmp_path / artifacts[name]["path"]
    content = json.dumps(export).encode()
    file.write_bytes(content)
    artifacts[name]["sha256"] = f"sha256:{hashlib.sha256(content).hexdigest()}"


@pytest.fixture
def source_selection(bundle, tmp_path):
    session = bundle["session"]
    common = {key: session[key] for key in ("session_id", "clock_domain")}
    states = {
        "schema": STATE_SCHEMA, **common, "robot_identity": session["robot_identity"],
        "recorder_version": session["recorder_version"], "samples": [],
    }
    measurements = {
        "schema": MEASUREMENT_SCHEMA, **common,
        **{key: session[key] for key in ("measurement_device", "frame_id", "calibration_id", "calibration_revision")},
        "samples": [],
    }
    pairs = []
    for i, observation in enumerate(bundle["observations"]):
        measurement_index = 500 + 2 * i
        state_index = 100 + 3 * i
        states["samples"].append({"index": state_index, "timestamp_ns": observation["robot_state_reference"]["timestamp_ns"]})
        measurements["samples"].append({
            "index": measurement_index, "timestamp_ns": observation["timestamp_ns"],
            **{key: observation[key] for key in (
                "independence_class", "quality_flags", "observed_position_m", "observed_orientation",
                "position_covariance_m2", "orientation_covariance_rad2",
            )},
        })
        pairs.append({
            **{key: observation[key] for key in ("observation_id", "pose_group_id", "synchronization_uncertainty_ns")},
            "partition": "fit" if i < 20 else "held_out", "measurement_index": measurement_index,
            "robot_state_index": state_index,
        })
    for name, export in (("robot_states", states), ("independent_measurements", measurements)):
        export["samples"].reverse()
        _save_export(tmp_path, bundle["artifacts"], name, export)
    return {
        "schema": SELECTION_SCHEMA, "dataset_id": bundle["dataset_id"], "session": session,
        "artifacts": bundle["artifacts"], "pairs": pairs,
    }


def _build(tmp_path, selection):
    manifest = tmp_path / "selection.json"
    manifest.write_text(json.dumps(selection), encoding="utf-8")
    return subprocess.run([sys.executable, str(BUILDER), str(manifest)], capture_output=True, text=True)


def test_builder_copies_actual_indexed_samples_and_round_trips(source_selection, tmp_path):
    completed = _build(tmp_path, source_selection)
    assert completed.returncode == 0, completed.stderr
    bundle = json.loads(completed.stdout)
    observation = bundle["observations"][20]
    assert observation["measurement_index"] == 540
    assert observation["timestamp_ns"] == 20_002_000
    assert observation["observed_position_m"] == [0.4, 0.1, 0.2]
    assert observation["robot_state_reference"] == {"index": 160, "timestamp_ns": 20_000_000}
    assert bundle["split"]["held_out"] == [f"obs-{i}" for i in range(20, 25)]
    manifest = tmp_path / "bundle.json"
    manifest.write_text(completed.stdout, encoding="utf-8")
    admission = _run(manifest)
    assert admission.returncode == 0, admission.stderr
    report = json.loads(admission.stdout)
    assert report["eligible_split_counts"] == {"fit": 20, "held_out": 5}
    assert report["physical_calibration"] == "NO"
    assert _run(manifest, "--expect-freeze", report["freeze_sha256"]).returncode == 0


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("measurement_index", 501, "measurement_index does not identify"),
    ("robot_state_index", 161, "robot_state_index does not identify"),
    ("measurement_index", True, "measurement_index does not identify"),
    ("observed_position_m", [0, 0, 0], "only selection metadata"),
    ("partition", "validation", "partition must be"),
])
def test_builder_rejects_bad_selection(source_selection, tmp_path, field, value, reason):
    source_selection["pairs"][20][field] = value
    blocked = _build(tmp_path, source_selection)
    assert blocked.returncode == 1
    assert blocked.stdout == ""
    assert reason in blocked.stderr


@pytest.mark.parametrize(("change", "reason"), [
    ("other clock", "clock_domain does not match"),
    ("other frame", "frame_id does not match"),
    ("other calibration", "calibration_revision does not match"),
    ("duplicate index", "duplicate source index"),
    ("late sample", "pairing tolerance"),
    ("uncleared sample", "quality_flags"),
])
def test_builder_cannot_admit_incorrect_source_data(source_selection, tmp_path, change, reason):
    artifacts = source_selection["artifacts"]
    source = tmp_path / artifacts["independent_measurements"]["path"]
    measurements = json.loads(source.read_bytes())
    sample = next(sample for sample in measurements["samples"] if sample["index"] == 540)
    if change == "other clock":
        measurements["clock_domain"] = "unpaired-clock"
    elif change == "other frame":
        measurements["frame_id"] = "different-frame"
    elif change == "other calibration":
        measurements["calibration_revision"] = "r2"
    elif change == "duplicate index":
        measurements["samples"].append(sample)
    elif change == "late sample":
        sample["timestamp_ns"] += 10_000
    elif change == "uncleared sample":
        sample["quality_flags"] = ["occlusion"]
    _save_export(tmp_path, artifacts, "independent_measurements", measurements)
    blocked = _build(tmp_path, source_selection)
    assert blocked.returncode == 1
    assert blocked.stdout == ""
    assert reason in blocked.stderr


def test_builder_rejects_changed_source_bytes(source_selection, tmp_path):
    source = tmp_path / source_selection["artifacts"]["robot_states"]["path"]
    source.write_bytes(source.read_bytes() + b"\n")
    blocked = _build(tmp_path, source_selection)
    assert blocked.returncode == 1
    assert blocked.stdout == ""
    assert "does not match its SHA-256" in blocked.stderr
