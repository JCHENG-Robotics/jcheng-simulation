#!/usr/bin/env python3
"""Check the nominal pose design of a planned G2 capture offline."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from itertools import combinations
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain, orientation_error  # noqa: E402
from jcheng_simulation_robots.kic_observation_admission import MINIMUM, parse_evidence_json  # noqa: E402
from jcheng_simulation_robots.kic_observation_design import (  # noqa: E402
    JOINTS, STANDARD_PROTOCOL, information_matrix, summarize_information,
)

DESIGN_SCHEMA = "jcheng.kic.capture_design.v1"


def _partitions(design: dict, chain: KicChain) -> dict[str, list[list[float]]]:
    if not isinstance(design, dict) or design.get("schema") != DESIGN_SCHEMA:
        raise ValueError(f"expected nominal design schema {DESIGN_SCHEMA}")
    if not isinstance(design.get("poses"), list):
        raise ValueError("expected a poses array")
    limits = {name: (chain.joints[name].lower, chain.joints[name].upper) for name in JOINTS}
    if any(lower is None or upper is None for lower, upper in limits.values()):
        raise ValueError("the six reference joints need position limits")
    partitions: dict[str, list[list[float]]] = {name: [] for name in MINIMUM}
    seen_groups = set()
    seen_states = set()
    for index, record in enumerate(design["poses"]):
        if not isinstance(record, dict):
            raise ValueError(f"poses[{index}] must be an object")
        group = record.get("pose_group_id")
        partition = record.get("partition")
        state = record.get("joint_positions_rad")
        if not isinstance(group, str) or not group or group != group.strip() or group in seen_groups:
            raise ValueError(f"poses[{index}] needs a nonempty, unique pose_group_id")
        if not isinstance(partition, str) or partition not in partitions:
            raise ValueError(f"{group}: partition must be fit or held_out")
        if not isinstance(state, list) or len(state) != len(JOINTS):
            raise ValueError(f"{group}: joint_positions_rad needs one value for each joint1 to joint6")
        for name, value in zip(JOINTS, state, strict=True):
            lower, upper = limits[name]
            if type(value) not in (int, float) or not lower <= value <= upper:
                raise ValueError(f"{group}: {name} is nonnumeric or outside the reference limit")
        if tuple(state) in seen_states:
            raise ValueError(f"{group}: nominal joint state already assigned")
        seen_groups.add(group)
        seen_states.add(tuple(state))
        partitions[partition].append(state)
    return partitions


def assess_design(design: dict, chain: KicChain) -> dict:
    partitions = _partitions(design, chain)
    protocol = STANDARD_PROTOCOL
    counts = {name: len(states) for name, states in partitions.items()}
    blockers = [
        f"{name}: need at least {minimum} distinct poses"
        for name, minimum in MINIMUM.items()
        if counts[name] < minimum
    ]
    fit = np.asarray(partitions["fit"], dtype=float)
    span = None
    orientation_span = None
    information = None
    if len(fit):
        span = dict(zip(JOINTS, np.ptp(fit, axis=0).tolist(), strict=True))
        for name, width in span.items():
            if width < protocol.joint_span_rad and not math.isclose(width, protocol.joint_span_rad):
                blockers.append(f"fit {name}: joint span below {protocol.joint_span_rad} rad")
        tcp_frames = [
            chain.forward(dict(zip(JOINTS, state, strict=True)))["link6"] for state in fit
        ]
        orientation_span = max(
            (orientation_error(first, second) for first, second in combinations(tcp_frames, 2)),
            default=0.0,
        )
        if math.isclose(orientation_span, 0.0, abs_tol=1e-7):
            blockers.append("fit poses have no modeled tool orientation diversity")
        information = summarize_information(information_matrix(
            chain,
            fit,
            position_sigma_m=protocol.position_sigma_m,
            orientation_sigma_rad=protocol.orientation_sigma_rad,
            tcp_offset_m=protocol.tcp_offset_m,
        ))
        condition = information["condition_number"]
        if information["rank"] != 9 or condition is None or condition > 1e6:
            blockers.append("fit information does not identify the nine-parameter reference model")

    bound_design = {"model_fingerprint": chain.fingerprint, "design": design}
    canonical = json.dumps(bound_design, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return {
        "schema": "jcheng.kic.capture_design_assessment.v1",
        "design_sha256": "sha256:" + hashlib.sha256(canonical).hexdigest(),
        "model_fingerprint": chain.fingerprint,
        "design_status": "BLOCKED" if blockers else "PASS",
        "nominal_pose_counts": counts,
        "fit_joint_span_rad": span,
        "fit_tool_orientation_span_rad": orientation_span,
        "fit_information": information,
        "assumed_position_sigma_m": protocol.position_sigma_m,
        "assumed_orientation_sigma_rad": protocol.orientation_sigma_rad,
        "nominal_tcp_offset_m": protocol.tcp_offset_m,
        "physical_capture": "NOT_EVALUATED",
        "motion_authority": "none",
        "blockers": blockers,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("design", type=Path)
    parser.add_argument("--arm-urdf", required=True, type=Path)
    parser.add_argument("--gripper-xacro", required=True, type=Path)
    args = parser.parse_args()
    try:
        chain = KicChain.from_urdf(args.arm_urdf, args.gripper_xacro)
        design = parse_evidence_json(args.design.read_text(encoding="utf-8"))
        report = assess_design(design, chain)
    except (KeyError, OSError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(report, indent=2, sort_keys=True, allow_nan=False))
    return 0 if report["design_status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
