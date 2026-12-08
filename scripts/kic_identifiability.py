#!/usr/bin/env python3
"""KIC-20261208-G1: identifiability of joint signs, zero offsets and TCP.

This is an offline analysis of the canonical historical states.  It does not
fit a mapping to make a trajectory look better.  It asks which alternatives
are distinguishable under the model limits and the base-plane constraint, and
which remain equivalent because no independent pose observation exists.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_identifiability.py \
      --reconstruction /path/.../1127-20-reconstruction \
      --out evidence/20261208_kic/identifiability.json
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, "ros2_ws/src/jcheng_simulation_robots")

from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _load_states(reconstruction: Path) -> tuple[np.ndarray, dict[str, object]]:
    manifest = json.loads((reconstruction / "manifest.json").read_text(encoding="utf-8"))
    data = np.load(reconstruction / "canonical_trajectories.npz")
    states = []
    for episode in manifest["episodes"]:
        states.append(np.asarray(data[f"{episode['episode_id']}_state"], dtype=np.float64))
    return np.concatenate(states), manifest


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconstruction", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--sign-stride", type=int, default=10)
    parser.add_argument("--offset-stride", type=int, default=50)
    args = parser.parse_args()
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    states, manifest = _load_states(Path(args.reconstruction))
    # Firmware/recorder envelope from the learning mapping.  Keep the numbers
    # here explicit so the identifiability report does not depend on that
    # repository at runtime.
    firmware_deg = {
        "joint1": (-150.0, 150.0),
        "joint2": (0.0, 180.0),
        "joint3": (-170.0, 0.0),
        "joint4": (-100.0, 100.0),
        "joint5": (-65.0, 65.0),
        "joint6": (-100.0, 130.0),
    }
    firmware = {name: (math.radians(low), math.radians(high)) for name, (low, high) in firmware_deg.items()}
    sampled = states[:: args.sign_stride]
    candidates = []
    for mask in range(64):
        signs = tuple(-1 if (mask >> index) & 1 else 1 for index in range(6))
        q = sampled[:, :6] * np.asarray(signs)
        urdf_violations = 0
        firmware_violations = 0
        for index, name in enumerate(JOINTS):
            joint = chain.joints[name]
            urdf_violations += int(np.count_nonzero((q[:, index] < joint.lower - 1e-9) | (q[:, index] > joint.upper + 1e-9)))
            lower, upper = firmware[name]
            firmware_violations += int(np.count_nonzero((q[:, index] < lower - 1e-9) | (q[:, index] > upper + 1e-9)))
        z_min = 1e9
        z_max = -1e9
        below = 0
        for row in q[:: max(1, len(q) // 96)]:
            values = {name: float(row[index]) for index, name in enumerate(JOINTS)}
            values["gripper"] = 0.05
            pose = chain.forward(values)["link6"]
            z_min = min(z_min, float(pose[2, 3]))
            z_max = max(z_max, float(pose[2, 3]))
            below += int(pose[2, 3] < 0.0)
        candidates.append(
            {
                "signs": signs,
                "urdf_violations": urdf_violations,
                "firmware_violations": firmware_violations,
                "link6_z_min_m": z_min,
                "link6_z_max_m": z_max,
                "samples_below_base": below,
                "plausible_under_firmware_and_base": firmware_violations == 0 and below == 0,
                "plausible_under_all_including_urdf": urdf_violations == 0
                and firmware_violations == 0
                and below == 0,
            }
        )
    plausible = [item for item in candidates if item["plausible_under_firmware_and_base"]]
    plausible_all = [item for item in candidates if item["plausible_under_all_including_urdf"]]
    # Jacobian rank and sensitivity at historical configurations.
    jacobian_singular_values = []
    column_norms = []
    rank_counts = {6: 0, 5: 0, 4: 0, 3: 0, 2: 0, 1: 0, 0: 0}
    for row in states[:: max(1, len(states) // 300)]:
        base = {name: float(row[index]) for index, name in enumerate(JOINTS)}
        base["gripper"] = 0.05
        jac = np.zeros((6, 6))
        eps = 1e-6
        for index, name in enumerate(JOINTS):
            plus = dict(base)
            minus = dict(base)
            plus[name] += eps
            minus[name] -= eps
            t_plus = chain.forward(plus)["link6"]
            t_minus = chain.forward(minus)["link6"]
            jac[:3, index] = (t_plus[:3, 3] - t_minus[:3, 3]) / (2 * eps)
            r_delta = t_plus[:3, :3] @ t_minus[:3, :3].T
            angle = math.acos(max(-1.0, min(1.0, (float(np.trace(r_delta)) - 1.0) / 2.0)))
            if angle < 1e-12:
                omega = np.zeros(3)
            else:
                axis = np.array(
                    [
                        r_delta[2, 1] - r_delta[1, 2],
                        r_delta[0, 2] - r_delta[2, 0],
                        r_delta[1, 0] - r_delta[0, 1],
                    ]
                )
                norm = np.linalg.norm(axis)
                omega = axis / norm * angle / (2 * eps) if norm > 0 else np.zeros(3)
            jac[3:, index] = omega
        singular = np.linalg.svd(jac, compute_uv=False)
        jacobian_singular_values.append(singular.tolist())
        column_norms.append(np.linalg.norm(jac, axis=0).tolist())
        rank = int(np.sum(singular > 1e-6))
        rank_counts[rank] = rank_counts.get(rank, 0) + 1
    singular_array = np.asarray(jacobian_singular_values)
    # Single-joint zero-offset alternatives: can a constant offset remain
    # inside the firmware envelope and above the base plane?  This is a
    # distinguishability check, not a fit.
    offset_alternatives = []
    base_sample = states[:: args.offset_stride]
    for index, name in enumerate(JOINTS):
        for offset_deg in (-5.0, -1.0, 0.0, 1.0, 5.0):
            q = base_sample[:, :6].copy()
            q[:, index] += math.radians(offset_deg)
            violations = 0
            for column, joint_name in enumerate(JOINTS):
                joint = chain.joints[joint_name]
                violations += int(np.count_nonzero((q[:, column] < joint.lower - 1e-9) | (q[:, column] > joint.upper + 1e-9)))
            firmware_violations = 0
            for column, joint_name in enumerate(JOINTS):
                lower, upper = firmware[joint_name]
                firmware_violations += int(
                    np.count_nonzero(
                        (q[:, column] < lower - 1e-9) | (q[:, column] > upper + 1e-9)
                    )
                )
            below = 0
            for row in q:
                values = {joint_name: float(row[column]) for column, joint_name in enumerate(JOINTS)}
                values["gripper"] = 0.05
                if chain.forward(values)["link6"][2, 3] < 0.0:
                    below += 1
            offset_alternatives.append(
                {
                    "joint": name,
                    "offset_deg": offset_deg,
                    "urdf_violations": violations,
                    "firmware_violations": firmware_violations,
                    "samples_below_base": below,
                    "plausible_under_firmware_and_base": firmware_violations == 0 and below == 0,
                    "plausible_under_all_including_urdf": violations == 0
                    and firmware_violations == 0
                    and below == 0,
                }
            )
    plausible_offsets = [
        item for item in offset_alternatives if item["plausible_under_firmware_and_base"]
    ]
    plausible_offsets_all = [
        item for item in offset_alternatives if item["plausible_under_all_including_urdf"]
    ]
    payload = {
        "schema": "jcheng.kic.identifiability.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "dataset_fingerprint": manifest["dataset_fingerprint"]["fingerprint"],
        "mapping_fingerprint": manifest["mapping"]["fingerprint"],
        "states_sampled_for_signs": len(sampled),
        "sign_candidates": {
            "evaluated": 64,
            "plausible_count_firmware_and_base": len(plausible),
            "plausible_firmware_and_base": plausible,
            "plausible_count_including_urdf": len(plausible_all),
            "plausible_including_urdf": plausible_all,
            "all": candidates,
            "interpretation": (
                "Plausibility under declared limits and z>=0 is a necessary condition, "
                "not an independent observation. More than one candidate means the "
                "signs are not identifiable from this data alone."
            ),
        },
        "jacobian": {
            "samples": len(jacobian_singular_values),
            "rank_counts": rank_counts,
            "singular_value_min_median": float(np.median(singular_array[:, -1])),
            "singular_value_max_median": float(np.median(singular_array[:, 0])),
            "column_norm_median": np.median(np.asarray(column_norms), axis=0).tolist(),
            "note": "6x6 geometric Jacobian of link6 (linear and angular); singular values are not a calibration.",
        },
        "zero_offsets": {
            "tested": len(offset_alternatives),
            "plausible_count_firmware_and_base": len(plausible_offsets),
            "plausible_firmware_and_base": plausible_offsets,
            "plausible_count_including_urdf": len(plausible_offsets_all),
            "plausible_including_urdf": plausible_offsets_all,
            "verdict": "NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA" if plausible_offsets else "LIMIT_CONSTRAINED",
            "note": "A constant offset that keeps all frames inside limits and above the base plane cannot be excluded without an independent pose.",
        },
        "verdicts": {
            "joint_ordering": "DOCUMENTED_BY_EXPLICIT_FIELD_NAMES; physical order not independently observed",
            "unit_mapping_reference": "VERIFIED_BY_EXACT_FRAME_MATCH",
            "unit_mapping_1127_20": "INFERRED_FROM_SCHEMA_AND_REFERENCE_RECORDER",
            "sign_set": "NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA" if len(plausible) != 1 else "UNIQUE_UNDER_DECLARED_CONSTRAINTS",
            "zero_offsets": "NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA" if plausible_offsets else "LIMIT_CONSTRAINED",
            "base_frame": "NOT_IDENTIFIABLE_WITHOUT_INDEPENDENT_POSE",
            "tcp": "NOT_IDENTIFIABLE_WITHOUT_INDEPENDENT_POSE",
            "gripper_direction_1127_20": "INFERRED_FROM_GRIPPER_SEQUENCE; no independent finger observation",
        },
        "required_observations": [
            "Recorder manifest/version and MotorCalibration for 1127-20",
            "One independent end-effector or object pose with a known frame and time sync",
            "A physical zero-pose measurement or a known reference posture",
            "A gripper video/force observation that resolves open/closed direction",
            "A measured TCP and base-to-cell transform",
        ],
        "limitations": [
            "No independent historical pose observation is available.",
            "The plausibility test uses the URDF limits and z>=0 only.",
            "The canonical states themselves are derived with the inferred mapping.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(json.dumps({"plausible_signs": len(plausible), "plausible_offsets": len(plausible_offsets), "rank_counts": rank_counts}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
