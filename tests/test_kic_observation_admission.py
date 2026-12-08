"""Regression tests for the G2 evidence intake and frozen split."""

from __future__ import annotations

import hashlib
import json
import subprocess
import sys
from pathlib import Path

import pytest

from jcheng_simulation_robots.kic_observation_admission import ARTIFACTS, BUNDLE_SCHEMA, assess_bundle

CLI = Path(__file__).resolve().parents[1] / "scripts" / "kic_admit_observations.py"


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
