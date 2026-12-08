"""KIC G1.2: read-only diagnostic report builder.

The builder consumes existing KIC evidence JSON.  It does not read raw data,
run a robot, or invent a success state.  Missing evidence is reported as
UNKNOWN/BLOCKED, which is the intended fail-closed behaviour for a Studio or
CLI consumer.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping


def _read(path: str | Path | None) -> dict[str, Any] | None:
    if path is None:
        return None
    target = Path(path)
    if not target.is_file():
        return None
    payload = json.loads(target.read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError(f"expected a JSON object: {target}")
    return payload


def _object(value: object) -> dict[str, Any]:
    return value if isinstance(value, dict) else {}


def _engine_verdict(
    evidence: dict[str, Any] | None,
    reference_fingerprint: str | None,
    engine: str,
    blocked: list[str],
) -> str:
    if not evidence:
        blocked.append(f"{engine}_EVIDENCE_NOT_PROVIDED")
        return "NOT_PROVIDED"
    verdict = evidence.get("verdict", "BLOCKED")
    evidence_fingerprint = _object(evidence.get("model")).get("reference_fingerprint")
    if verdict == "PASS" or evidence_fingerprint:
        if not reference_fingerprint or not evidence_fingerprint:
            blocked.append(f"{engine}_REFERENCE_FINGERPRINT_MISSING")
            return "BLOCKED"
        if evidence_fingerprint != reference_fingerprint:
            blocked.append(f"{engine}_REFERENCE_FINGERPRINT_MISMATCH")
            return "BLOCKED"
    return verdict


def build_diagnostic_report(
    *,
    dataset_audit: str | Path,
    reference_fk: str | Path,
    uncertainty: str | Path | None = None,
    mujoco: str | Path | None = None,
    gazebo: str | Path | None = None,
) -> dict[str, Any]:
    audit = _read(dataset_audit)
    fk = _read(reference_fk)
    uncertainty_data = _read(uncertainty)
    mujoco_data = _read(mujoco)
    gazebo_data = _read(gazebo)
    if audit is None:
        raise FileNotFoundError(dataset_audit)
    candidates = audit.get("mapping_candidates", {})
    preferred = "piper_m100_100_calibrated_inverted_gripper_v1"
    preferred_data = candidates.get(preferred, {})
    fk_evidence = fk or {}
    model = _object(fk_evidence.get("model"))
    zero = _object(_object(fk_evidence.get("configurations")).get("zero"))
    limits = _object(model.get("joints"))
    zero_link6 = _object(_object(zero.get("links")).get("link6")).get("translation_m")
    valid_translation = isinstance(zero_link6, list) and len(zero_link6) == 3 and all(
        type(value) in (int, float) and math.isfinite(value) for value in zero_link6
    )
    fingerprint = model.get("fingerprint")
    fk_ready = (
        isinstance(fingerprint, str) and bool(fingerprint.strip())
        and bool(limits) and all(isinstance(joint, dict) for joint in limits.values())
        and valid_translation
    )
    blocked = []
    if not fk_ready:
        blocked.append("REFERENCE_FK_NOT_PROVIDED" if fk is None else "REFERENCE_FK_EVIDENCE_INCOMPLETE")
    if audit.get("mapping_applicability") != "VERIFIED":
        blocked.append("DATASET_MAPPING_NOT_VERIFIED")
    if not uncertainty_data:
        blocked.append("TCP_UNCERTAINTY_NOT_PROVIDED")
    reference_fingerprint = fingerprint if fk_ready else None
    mujoco_verdict = _engine_verdict(mujoco_data, reference_fingerprint, "MUJOCO", blocked)
    gazebo_verdict = _engine_verdict(gazebo_data, reference_fingerprint, "GAZEBO", blocked)
    mujoco_metrics = mujoco_data if mujoco_verdict != "BLOCKED" and mujoco_data else {}
    gazebo_metrics = gazebo_data if gazebo_verdict != "BLOCKED" and gazebo_data else {}
    if preferred_data.get("status") != "EVALUATED":
        blocked.append("PREFERRED_MAPPING_NOT_EVALUATED")
    return {
        "schema": "jcheng.kic.diagnostic.v1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "dataset": {
            "root": audit.get("dataset_root"),
            "fingerprint": audit.get("dataset_fingerprint", {}).get("fingerprint"),
            "episodes": audit.get("dataset_fingerprint", {}).get("total_episodes"),
            "frames": audit.get("dataset_fingerprint", {}).get("total_frames"),
            "representation": "single_arm_7d",
            "detected_state_names": audit.get("dataset_fingerprint", {}).get("feature_names", {}).get("state"),
        },
        "mapping": {
            "preferred": preferred,
            "preferred_status": preferred_data.get("status", "UNKNOWN"),
            "applicability": audit.get("mapping_applicability", "UNKNOWN"),
            "source_unit": preferred_data.get("mapping", {}).get("source_unit"),
            "gripper_inverted": preferred_data.get("mapping", {}).get("gripper_inverted"),
            "candidates": {
                key: value.get("status", "UNKNOWN") for key, value in candidates.items()
            },
        },
        "model": {
            "id": model.get("root"),
            "fingerprint": model.get("fingerprint"),
            "joint_count": len(limits),
            "joint_limits": limits,
            "zero_link6_m": zero_link6 if valid_translation else None,
            "zero_gripper": zero.get("gripper"),
        },
        "engines": {
            "mujoco": {
                "provided": mujoco_data is not None,
                "verdict": mujoco_verdict,
                "max_translation_m": mujoco_metrics.get("translation_error", {}).get("max_m"),
                "max_orientation_rad": mujoco_metrics.get("orientation_error", {}).get("max_rad"),
            },
            "gazebo": {
                "provided": gazebo_data is not None,
                "verdict": gazebo_verdict,
                "test_kind": (gazebo_data or {}).get("test_kind"),
                "max_translation_m": gazebo_metrics.get("translation_error", {}).get("max_m"),
                "max_orientation_rad": gazebo_metrics.get("orientation_error", {}).get("max_rad"),
            },
        },
        "uncertainty": {
            "provided": uncertainty_data is not None,
            "tcp_candidates": (uncertainty_data or {}).get("tcp_candidates"),
            "monte_carlo_1deg_p95_m": (
                (uncertainty_data or {}).get("monte_carlo", {}).get("1deg", {}).get("translation_p95_m")
            ),
            "uncertainty_type": (uncertainty_data or {}).get("uncertainty_type"),
        },
        "blocked": blocked,
        "status": {
            "data_semantics": "INFERRED" if audit.get("mapping_applicability") != "VERIFIED" else "VERIFIED",
            "reference_fk": "READY" if fk_ready else "BLOCKED",
            "mujoco": "PASS" if mujoco_verdict == "PASS" else "NOT_PROVIDED_OR_BLOCKED",
            "gazebo": "PASS" if gazebo_verdict == "PASS" else "NOT_PROVIDED_OR_BLOCKED",
            "physical_calibration": "NO",
        },
        "limitations": [
            "This report consumes evidence; it does not create new physical evidence.",
            "A missing section is not a pass.",
            "No candidate calibration is applied to a model or controller.",
        ],
    }


def render_markdown(report: Mapping[str, Any]) -> str:
    dataset = report["dataset"]
    mapping = report["mapping"]
    model = report["model"]
    engines = report["engines"]
    uncertainty = report["uncertainty"]
    lines = [
        "# KIC kinematic diagnostic",
        "",
        "Offline/read-only. No motion authority.",
        "",
        "## Dataset",
        "",
        f"- Root: `{dataset.get('root')}`",
        f"- Fingerprint: `{dataset.get('fingerprint')}`",
        f"- Episodes/frames: {dataset.get('episodes')} / {dataset.get('frames')}",
        f"- Representation: `{dataset.get('representation')}`",
        f"- State names: `{dataset.get('detected_state_names')}`",
        "",
        "## Mapping",
        "",
        f"- Preferred: `{mapping.get('preferred')}` ({mapping.get('preferred_status')})",
        f"- Applicability: **{mapping.get('applicability')}**",
        f"- Source unit: `{mapping.get('source_unit')}`",
        f"- Gripper inverted: `{mapping.get('gripper_inverted')}`",
        "",
        "## Model",
        "",
        f"- Fingerprint: `{model.get('fingerprint')}`",
        f"- Joints: {model.get('joint_count')}",
        f"- Zero link6: `{model.get('zero_link6_m')}`",
        "",
        "## Engines",
        "",
        f"- MuJoCo: {engines['mujoco']['verdict']} (max {engines['mujoco']['max_translation_m']} m / {engines['mujoco']['max_orientation_rad']} rad)",
        f"- Gazebo: {engines['gazebo']['verdict']} ({engines['gazebo']['test_kind']})",
        "",
        "## Uncertainty",
        "",
        f"- 1° zero-offset TCP p95: `{uncertainty.get('monte_carlo_1deg_p95_m')}` m",
        f"- TCP candidates are in the evidence JSON and are not selected here.",
        "",
        "## Blocked / unverified",
        "",
    ]
    lines.extend(f"- `{item}`" for item in report["blocked"]) if report["blocked"] else lines.append("- none recorded")
    lines += [
        "",
        "## Status",
        "",
        f"- Data semantics: **{report['status']['data_semantics']}**",
        f"- Reference FK: **{report['status']['reference_fk']}**",
        f"- MuJoCo: **{report['status']['mujoco']}**",
        f"- Gazebo: **{report['status']['gazebo']}**",
        f"- Physical calibration: **{report['status']['physical_calibration']}**",
        "",
        "This is a diagnostic view of existing KIC evidence, not a calibration certificate.",
    ]
    return "\n".join(lines) + "\n"
