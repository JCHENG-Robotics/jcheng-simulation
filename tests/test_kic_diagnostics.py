"""Read-only KIC diagnostic report tests."""

from __future__ import annotations

import json

from jcheng_simulation_robots.kic_diagnostics import build_diagnostic_report, render_markdown


def _write(path, payload):
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


def _reference_fk(path):
    return _write(
        path,
        {
            "model": {"root": "world", "fingerprint": "sha256:model", "joints": {"joint1": {}}},
            "configurations": {
                "zero": {"links": {"link6": {"translation_m": [0, 0, 0.2]}}, "gripper": {"available": True}}
            },
        },
    )


def test_missing_evidence_is_blocked_not_passed(tmp_path):
    audit = _write(
        tmp_path / "audit.json",
        {
            "dataset_root": "synthetic",
            "dataset_fingerprint": {
                "fingerprint": "sha256:test",
                "total_episodes": 1,
                "total_frames": 2,
                "feature_names": {"state": ["joint1.pos"]},
            },
            "mapping_applicability": "INFERRED",
            "mapping_candidates": {
                "piper_m100_100_calibrated_inverted_gripper_v1": {
                    "status": "EVALUATED",
                    "mapping": {"source_unit": "normalized_m100_100", "gripper_inverted": True},
                }
            },
        },
    )
    fk = _reference_fk(tmp_path / "fk.json")
    report = build_diagnostic_report(dataset_audit=audit, reference_fk=fk)
    assert report["status"]["physical_calibration"] == "NO"
    assert report["status"]["reference_fk"] == "READY"
    assert "MUJOCO_EVIDENCE_NOT_PROVIDED" in report["blocked"]
    assert "GAZEBO_EVIDENCE_NOT_PROVIDED" in report["blocked"]
    markdown = render_markdown(report)
    assert "Physical calibration: **NO**" in markdown
    assert "not a calibration certificate" in markdown


def test_missing_or_incomplete_reference_fk_is_blocked(tmp_path):
    audit = _write(tmp_path / "audit.json", {})
    missing = tmp_path / "missing.json"
    incomplete = _write(tmp_path / "incomplete.json", {})
    for path, blocker in (
        (missing, "REFERENCE_FK_NOT_PROVIDED"),
        (incomplete, "REFERENCE_FK_EVIDENCE_INCOMPLETE"),
    ):
        report = build_diagnostic_report(dataset_audit=audit, reference_fk=path)
        assert report["status"]["reference_fk"] == "BLOCKED"
        assert blocker in report["blocked"]
        assert "Reference FK: **BLOCKED**" in render_markdown(report)


def test_engine_pass_is_only_numeric(tmp_path):
    audit = _write(
        tmp_path / "audit.json",
        {
            "dataset_root": "synthetic",
            "dataset_fingerprint": {"fingerprint": "sha256:test"},
            "mapping_applicability": "VERIFIED",
            "mapping_candidates": {
                "piper_m100_100_calibrated_inverted_gripper_v1": {
                    "status": "EVALUATED",
                    "mapping": {"source_unit": "normalized_m100_100", "gripper_inverted": True},
                }
            },
        },
    )
    fk = _reference_fk(tmp_path / "fk.json")
    model = {"reference_fingerprint": "sha256:model"}
    mujoco = _write(tmp_path / "mujoco.json", {"model": model, "verdict": "PASS", "translation_error": {"max_m": 1e-7}, "orientation_error": {"max_rad": 1e-7}})
    gazebo = _write(tmp_path / "gazebo.json", {"model": model, "verdict": "PASS", "test_kind": "URDF_TO_SDF_CONVERSION"})
    report = build_diagnostic_report(dataset_audit=audit, reference_fk=fk, mujoco=mujoco, gazebo=gazebo)
    assert report["status"]["mujoco"] == "PASS"
    assert report["status"]["gazebo"] == "PASS"
    assert report["status"]["physical_calibration"] == "NO"
    assert report["engines"]["gazebo"]["test_kind"] == "URDF_TO_SDF_CONVERSION"


def test_engine_pass_requires_matching_reference_fingerprint(tmp_path):
    audit = _write(tmp_path / "audit.json", {})
    fk = _reference_fk(tmp_path / "fk.json")
    mujoco = _write(tmp_path / "mujoco.json", {
        "model": {"reference_fingerprint": "sha256:different-model"},
        "verdict": "PASS",
        "translation_error": {"max_m": 1e-7},
    })
    gazebo = _write(tmp_path / "gazebo.json", {"verdict": "PASS"})
    report = build_diagnostic_report(dataset_audit=audit, reference_fk=fk, mujoco=mujoco, gazebo=gazebo)
    assert report["status"]["reference_fk"] == "READY"
    assert report["engines"]["mujoco"]["verdict"] == report["engines"]["gazebo"]["verdict"] == "BLOCKED"
    assert report["engines"]["mujoco"]["max_translation_m"] is None
    assert "MUJOCO_REFERENCE_FINGERPRINT_MISMATCH" in report["blocked"]
    assert "GAZEBO_REFERENCE_FINGERPRINT_MISSING" in report["blocked"]
