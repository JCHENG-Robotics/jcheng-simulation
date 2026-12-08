"""Offline intake for the standard KIC G2 observation protocol."""

from __future__ import annotations

import hashlib
import json
import math
import re
from pathlib import Path
from typing import Any

import numpy as np

from .kic_observation_design import STANDARD_PROTOCOL

BUNDLE_SCHEMA = "jcheng.kic.observation_bundle.v1"
RESULT_SCHEMA = "jcheng.kic.observation_admission.v1"
POLICY = "kic.g2.standard.v1"
DIGEST = re.compile(r"sha256:[0-9a-f]{64}")
MINIMUM = {"fit": STANDARD_PROTOCOL.poses, "held_out": 5}
ARTIFACTS = (
    "recorder_manifest", "motor_calibration", "robot_states",
    "independent_measurements", "measurement_calibration", "clock_alignment",
)
SESSION_TEXT_FIELDS = (
    "session_id", "robot_identity", "recorder_version", "measurement_device",
    "calibration_id", "calibration_revision", "frame_id", "clock_domain",
    "ground_truth_provenance",
)


def _text(value: Any) -> bool:
    return isinstance(value, str) and bool(value.strip())


def is_nonnegative_int(value: Any) -> bool:
    return type(value) is int and value >= 0


def parse_evidence_json(text: str) -> Any:
    """Read unambiguous JSON before validating an evidence record."""

    def unique_keys(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f"duplicate JSON key {key!r}")
            result[key] = value
        return result

    def finite_number(value: str) -> float:
        return _number(float(value))

    return json.loads(
        text, object_pairs_hook=unique_keys, parse_float=finite_number, parse_constant=finite_number
    )


def _number(value: Any) -> float:
    try:
        if type(value) in (int, float) and math.isfinite(value):
            return float(value)
    except OverflowError:
        pass
    raise ValueError("expected a finite number")


def _vector(value: Any, length: int) -> np.ndarray:
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f"expected {length} coordinates")
    return np.array([_number(item) for item in value])


def _matrix(value: Any) -> np.ndarray:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("expected a 3×3 matrix")
    return np.array([_vector(row, 3) for row in value])


def _rotation_matrix(value: Any) -> np.ndarray:
    if isinstance(value, dict) and value.keys() == {"xyzw"}:
        quat = _vector(value["xyzw"], 4)
        norm = math.hypot(*quat)
        if math.isclose(norm, 1.0, rel_tol=0.0, abs_tol=1e-6):
            x, y, z, w = quat / norm
            return np.array([
                [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
            ])
        raise ValueError("orientation quaternion must have unit norm")
    if isinstance(value, dict) and value.keys() == {"matrix"}:
        rotation = _matrix(value["matrix"])
        if (
            np.abs(rotation).max() <= 1.0 + 1e-6
            and np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-6)
            and math.isclose(float(np.linalg.det(rotation)), 1.0, rel_tol=0, abs_tol=1e-6)
        ):
            return rotation
        raise ValueError("orientation matrix must be a proper rotation")
    raise ValueError("orientation needs exactly one xyzw quaternion or rotation matrix")


def _check_covariance(value: Any, limit: float, field: str) -> None:
    if isinstance(value, list):
        covariance = _matrix(value)
        # A positive definite covariance below the variance budget cannot
        # have a component larger than that budget.
        if np.abs(covariance).max() > limit**2:
            raise ValueError(f"{field} exceeds the standard 1σ limit")
        if not np.allclose(covariance, covariance.T, rtol=0, atol=limit**2 * 1e-9):
            raise ValueError(f"{field} must be symmetric")
        smallest, _, largest = np.linalg.eigvalsh(covariance)
    else:
        smallest = largest = _number(value)
    if smallest <= 0:
        raise ValueError(f"{field} must be positive definite")
    if largest > limit**2 and not math.isclose(largest, limit**2, rel_tol=1e-12):
        raise ValueError(f"{field} exceeds the standard 1σ limit")


def artifact_location(root: Path, reference: Any) -> tuple[Path, str]:
    if not isinstance(reference, dict):
        raise ValueError("missing artifact reference")
    path_text, expected = reference.get("path"), reference.get("sha256")
    if not _text(path_text) or not isinstance(expected, str) or not DIGEST.fullmatch(expected):
        raise ValueError("expected a relative path and sha256 digest")
    relative = Path(path_text)
    if relative.is_absolute():
        raise ValueError("artifact path must be relative to the bundle")
    root = root.resolve()
    try:
        path = (root / relative).resolve(strict=True)
        if not path.is_relative_to(root) or not path.is_file():
            raise ValueError("artifact must be a regular file inside the bundle directory")
    except (OSError, RuntimeError) as exc:
        raise ValueError("artifact is missing or unreadable") from exc
    return path, expected


def _artifact_digest(root: Path, reference: Any) -> str:
    path, expected = artifact_location(root, reference)
    try:
        digest = hashlib.sha256()
        with path.open("rb") as handle:
            for block in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(block)
    except (OSError, RuntimeError) as exc:
        raise ValueError("artifact is missing or unreadable") from exc
    if f"sha256:{digest.hexdigest()}" != expected:
        raise ValueError("artifact content does not match its SHA-256")
    return expected


def _observation_keys(record: Any, pair_limit: int | None) -> dict[str, str | int | tuple[float, ...]]:
    if not isinstance(record, dict):
        raise ValueError("expected an observation object")
    for field in ("observation_id", "pose_group_id"):
        if not _text(record.get(field)):
            raise ValueError(f"missing {field}")
    if record.get("independence_class") != "independent":
        raise ValueError("observation must be classified as independent")
    if record.get("quality_flags") != []:
        raise ValueError("quality_flags must be an empty list after quality review")
    if not is_nonnegative_int(record.get("measurement_index")):
        raise ValueError("measurement_index must be a nonnegative integer")
    state = record.get("robot_state_reference")
    if not isinstance(state, dict) or not is_nonnegative_int(state.get("index")):
        raise ValueError("robot_state_reference needs a canonical state index")
    observed_time, state_time = record.get("timestamp_ns"), state.get("timestamp_ns")
    uncertainty = record.get("synchronization_uncertainty_ns")
    if not all(is_nonnegative_int(item) for item in (observed_time, state_time, uncertainty)):
        raise ValueError("sample timestamps and synchronization uncertainty must be nonnegative integer nanoseconds")
    if pair_limit is not None and abs(observed_time - state_time) + uncertainty > pair_limit:
        raise ValueError("sample separation plus synchronization uncertainty exceeds the declared pairing tolerance")
    position = _vector(record.get("observed_position_m"), 3)
    rotation = _rotation_matrix(record.get("observed_orientation"))
    _check_covariance(record.get("position_covariance_m2"), STANDARD_PROTOCOL.position_sigma_m, "position_covariance_m2")
    _check_covariance(record.get("orientation_covariance_rad2"), STANDARD_PROTOCOL.orientation_sigma_rad, "orientation_covariance_rad2")
    return {
        "observation_id": record["observation_id"],
        "pose_group_id": record["pose_group_id"],
        "measurement_index": record["measurement_index"],
        "measurement_timestamp_ns": observed_time,
        "canonical_state_index": state["index"],
        "canonical_state_timestamp_ns": state_time,
        # Canonicalize equivalent quaternion signs and rotation encodings.
        "observed_pose": tuple(round(float(value), 12) for value in (*position, *rotation.ravel())),
    }


def _check_split(split: Any, eligible: set[str], blockers: list[str]) -> dict[str, int]:
    split = split if isinstance(split, dict) else {}
    partitions: dict[str, set[str]] = {}
    counts = {}
    for name, minimum in MINIMUM.items():
        ids = split.get(name)
        if not isinstance(ids, list) or not all(_text(item) for item in ids):
            blockers.append(f"split.{name}: expected a list of observation IDs")
            ids = []
        partitions[name] = set(ids)
        if len(partitions[name]) != len(ids):
            blockers.append(f"split.{name}: observation IDs must be unique")
        if partitions[name] - eligible:
            blockers.append(f"split.{name}: references unknown or rejected observations")
        counts[name] = len(partitions[name] & eligible)
        if counts[name] < minimum:
            blockers.append(f"split.{name}: {counts[name]} eligible observations, need at least {minimum}")
    if partitions["fit"] & partitions["held_out"]:
        blockers.append("split: an observation is assigned to both fit and held_out")
    if eligible - (partitions["fit"] | partitions["held_out"]):
        blockers.append("split: every eligible observation must be assigned")
    return counts


def assess_bundle(bundle: Any, root: Path, expected_freeze: str | None = None) -> dict[str, Any]:
    """Check declared evidence and freeze the exact successfully checked bundle."""
    blockers: list[str] = []
    result = {
        "schema": RESULT_SCHEMA, "policy": POLICY, "intake_status": "BLOCKED",
        "k2_acceptance": "NOT_EVALUATED", "physical_calibration": "NO",
        "dataset_id": None, "observation_count": 0, "eligible_split_counts": dict.fromkeys(MINIMUM, 0),
        "freeze_sha256": None, "blockers": blockers,
    }
    if not isinstance(bundle, dict) or bundle.get("schema") != BUNDLE_SCHEMA:
        blockers.append(f"expected bundle schema {BUNDLE_SCHEMA}")
        return result
    dataset_id = bundle.get("dataset_id")
    if not _text(dataset_id):
        blockers.append("dataset_id: required")
    session = bundle.get("session")
    session = session if isinstance(session, dict) else {}
    if session.get("source_kind") != "recorded":
        blockers.append("session.source_kind: requires recorded evidence")
    for field in SESSION_TEXT_FIELDS:
        if not _text(session.get(field)):
            blockers.append(f"session.{field}: required")
    pair_limit = session.get("pairing_tolerance_ns")
    if not is_nonnegative_int(pair_limit):
        blockers.append("session.pairing_tolerance_ns: expected a nonnegative integer")
        pair_limit = None
    artifacts = bundle.get("artifacts")
    artifacts = artifacts if isinstance(artifacts, dict) else {}
    digests = {}
    for name in ARTIFACTS:
        try:
            digests[name] = _artifact_digest(root, artifacts.get(name))
        except ValueError as exc:
            blockers.append(f"artifacts.{name}: {exc}")
    if "independent_measurements" in digests and digests["independent_measurements"] == digests.get("robot_states"):
        blockers.append("artifacts: independent measurements and robot states have identical content")

    observations = bundle.get("observations")
    if not isinstance(observations, list):
        blockers.append("observations: expected a list")
        observations = []
    eligible: set[str] = set()
    seen: dict[str, set[str | int | tuple[float, ...]]] = {}
    for index, record in enumerate(observations):
        try:
            keys = _observation_keys(record, pair_limit)
        except ValueError as exc:
            blockers.append(f"observations[{index}]: {exc}")
            continue
        repeated = [name for name, value in keys.items() if value in seen.get(name, set())]
        for name, value in keys.items():
            seen.setdefault(name, set()).add(value)
        if repeated:
            blockers.append(f"observations[{index}]: reused {', '.join(repeated)}")
            continue
        eligible.add(record["observation_id"])

    counts = _check_split(bundle.get("split"), eligible, blockers)
    freeze = None
    if not blockers:
        canonical = json.dumps(
            {"policy": POLICY, "bundle": bundle}, sort_keys=True, separators=(",", ":"), allow_nan=False
        ).encode("utf-8")
        freeze = f"sha256:{hashlib.sha256(canonical).hexdigest()}"
        if expected_freeze is not None and freeze != expected_freeze:
            blockers.append("bundle does not match the expected frozen SHA-256")
            freeze = None
    result.update(
        dataset_id=dataset_id if _text(dataset_id) else None,
        intake_status="BLOCKED" if blockers else "PASS",
        observation_count=len(observations),
        eligible_split_counts=counts,
        freeze_sha256=freeze,
    )
    return result
