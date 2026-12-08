"""Assemble a KIC observation bundle from already aligned source exports."""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any

from .kic_observation_admission import (
    BUNDLE_SCHEMA,
    artifact_location,
    is_nonnegative_int,
    parse_evidence_json,
)

SELECTION_SCHEMA = "jcheng.kic.observation_selection.v1"
STATE_SCHEMA = "jcheng.kic.aligned_robot_states.v1"
MEASUREMENT_SCHEMA = "jcheng.kic.aligned_measurements.v1"
MEASUREMENT_FIELDS = (
    "independence_class", "quality_flags", "observed_position_m", "observed_orientation",
    "position_covariance_m2", "orientation_covariance_rad2",
)
PAIR_FIELDS = {
    "observation_id", "pose_group_id", "partition", "measurement_index",
    "robot_state_index", "synchronization_uncertainty_ns",
}


def _indexed_export(
    root: Path, reference: Any, name: str, schema: str, session: dict[str, Any], metadata_keys: tuple[str, ...],
) -> dict[int, dict[str, Any]]:
    try:
        path, expected = artifact_location(root, reference)
        content = path.read_bytes()
        if f"sha256:{hashlib.sha256(content).hexdigest()}" != expected:
            raise ValueError("artifact content does not match its SHA-256")
        export = parse_evidence_json(content.decode("utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"artifacts.{name}: {exc}") from exc
    if not isinstance(export, dict) or export.get("schema") != schema:
        raise ValueError(f"artifacts.{name}: expected {schema}")
    for key in ("session_id", "clock_domain", *metadata_keys):
        if export.get(key) is None or export[key] != session.get(key):
            raise ValueError(f"artifacts.{name}: {key} does not match the selected session")
    samples = export.get("samples")
    if not isinstance(samples, list):
        raise ValueError(f"artifacts.{name}: expected a samples array")
    index = {}
    for row, sample in enumerate(samples):
        if not isinstance(sample, dict) or not all(
            is_nonnegative_int(sample.get(key)) for key in ("index", "timestamp_ns")
        ):
            raise ValueError(f"artifacts.{name}.samples[{row}]: expected integer index and timestamp_ns")
        sample_index = sample["index"]
        if sample_index in index:
            raise ValueError(f"artifacts.{name}.samples[{row}]: duplicate source index")
        index[sample_index] = sample
    return index


def assemble_bundle(selection: Any, root: Path) -> dict[str, Any]:
    """Copy selected observations from their hashed source files."""
    if not isinstance(selection, dict) or selection.get("schema") != SELECTION_SCHEMA:
        raise ValueError(f"expected selection schema {SELECTION_SCHEMA}")
    session, artifacts = selection.get("session"), selection.get("artifacts")
    pairs = selection.get("pairs")
    if not isinstance(session, dict) or not isinstance(artifacts, dict) or not isinstance(pairs, list):
        raise ValueError("selection requires a session object, an artifacts object and a pairs array")

    measurements = _indexed_export(
        root, artifacts.get("independent_measurements"), "independent_measurements", MEASUREMENT_SCHEMA,
        session, ("measurement_device", "frame_id", "calibration_id", "calibration_revision"),
    )
    states = _indexed_export(
        root, artifacts.get("robot_states"), "robot_states", STATE_SCHEMA,
        session, ("robot_identity", "recorder_version"),
    )
    split: dict[str, list[str]] = {"fit": [], "held_out": []}
    observations = []
    for row, pair in enumerate(pairs):
        if not isinstance(pair, dict):
            raise ValueError(f"pairs[{row}]: expected an object")
        if pair.keys() - PAIR_FIELDS:
            raise ValueError(f"pairs[{row}]: provide only selection metadata and source indices")
        partition = pair.get("partition")
        if partition not in ("fit", "held_out"):
            raise ValueError(f"pairs[{row}]: partition must be fit or held_out")
        measurement_index = pair.get("measurement_index")
        state_index = pair.get("robot_state_index")
        if not is_nonnegative_int(measurement_index) or measurement_index not in measurements:
            raise ValueError(f"pairs[{row}]: measurement_index does not identify a source sample")
        if not is_nonnegative_int(state_index) or state_index not in states:
            raise ValueError(f"pairs[{row}]: robot_state_index does not identify a source sample")
        measurement, state = measurements[measurement_index], states[state_index]
        observations.append({
            "observation_id": pair.get("observation_id"),
            "pose_group_id": pair.get("pose_group_id"),
            "measurement_index": measurement_index,
            "timestamp_ns": measurement["timestamp_ns"],
            "robot_state_reference": {"index": state_index, "timestamp_ns": state["timestamp_ns"]},
            "synchronization_uncertainty_ns": pair.get("synchronization_uncertainty_ns"),
            **{field: measurement.get(field) for field in MEASUREMENT_FIELDS},
        })
        split[partition].append(pair.get("observation_id"))
    return {
        "schema": BUNDLE_SCHEMA, "dataset_id": selection.get("dataset_id"),
        "session": session, "artifacts": artifacts, "observations": observations, "split": split,
    }
