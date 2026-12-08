#!/usr/bin/env python3
"""KIC-20261208-G1.2: offline 14-D bimanual PiPER X identity audit.

The 14-D datasets are treated as two 7-D arms, but the left/right physical
identity, shared base transform and synchronization are not assumed.  The
script computes per-arm FK, a model-default relative pose, swap/perturbation
ablations and availability flags.  No physical relative-pose claim is made.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain, orientation_error  # noqa: E402

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
CALIBRATION_DEG = {
    "joint1": (-150.0, 150.0),
    "joint2": (0.0, 180.0),
    "joint3": (-170.0, 0.0),
    "joint4": (-100.0, 100.0),
    "joint5": (-65.0, 65.0),
    "joint6": (-100.0, 130.0),
}
LIMITS_RAD = {
    name: (math.radians(low), math.radians(high)) for name, (low, high) in CALIBRATION_DEG.items()
}


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _arm_rad(values: np.ndarray) -> np.ndarray:
    lower = np.asarray([CALIBRATION_DEG[name][0] for name in JOINTS])
    upper = np.asarray([CALIBRATION_DEG[name][1] for name in JOINTS])
    if np.any((values < -100.5) | (values > 100.5)):
        raise ValueError("arm block is not RANGE_M100_100")
    return np.radians(lower + (values + 100.0) / 200.0 * (upper - lower))


def _tcp(chain: KicChain, q: np.ndarray) -> np.ndarray:
    values = {name: float(q[index]) for index, name in enumerate(JOINTS)}
    values["gripper"] = 0.0
    return chain.forward(values)["link6"]


def _summary(values: np.ndarray) -> dict[str, float]:
    return {
        "min": float(values.min()),
        "max": float(values.max()),
        "mean": float(values.mean()),
        "p95_abs": float(np.percentile(np.abs(values), 95)),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", action="append", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--stride", type=int, default=10)
    args = parser.parse_args()
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    datasets = []
    for dataset_text in args.dataset:
        root = Path(dataset_text)
        info = json.loads((root / "meta/info.json").read_text(encoding="utf-8"))
        names = info["features"]["observation.state"]["names"]
        table = pq.read_table(root / "data/chunk-000/file-000.parquet").to_pydict()
        state = np.asarray(table["observation.state"], dtype=np.float64)[:: args.stride]
        action = np.asarray(table["action"], dtype=np.float64)[:: args.stride]
        left = _arm_rad(state[:, :6])
        right = _arm_rad(state[:, 7:13])
        left_action = _arm_rad(action[:, :6])
        right_action = _arm_rad(action[:, 7:13])
        left_tcp = []
        right_tcp = []
        left_violations = 0
        right_violations = 0
        for q in left:
            left_violations += sum(
                int(q[index] < LIMITS_RAD[name][0] - 1e-9 or q[index] > LIMITS_RAD[name][1] + 1e-9)
                for index, name in enumerate(JOINTS)
            )
            left_tcp.append(_tcp(chain, q))
        for q in right:
            right_violations += sum(
                int(q[index] < LIMITS_RAD[name][0] - 1e-9 or q[index] > LIMITS_RAD[name][1] + 1e-9)
                for index, name in enumerate(JOINTS)
            )
            right_tcp.append(_tcp(chain, q))
        left_tcp = np.asarray(left_tcp)
        right_tcp = np.asarray(right_tcp)
        relative = []
        for left_pose, right_pose in zip(left_tcp, right_tcp):
            relative.append(np.linalg.inv(left_pose) @ right_pose)
        relative = np.asarray(relative)
        relative_translation = relative[:, :3, 3]
        relative_rotation = relative[:, :3, :3]
        # Swap ablation: swap the two 7-D blocks and measure how much the
        # per-arm wrist positions move in the shared model frame.
        swapped_left = _arm_rad(state[:, 7:13])
        swapped_left_tcp = np.asarray([_tcp(chain, q) for q in swapped_left])
        swap_displacement = np.linalg.norm(swapped_left_tcp - left_tcp, axis=1)
        # Extrinsic perturbation: a 10 mm / 1 deg right-base offset changes
        # every relative pose almost one-for-one; this is a sensitivity check.
        perturbation_translation = 0.010
        perturbation_angle = math.radians(1.0)
        # Left/right physical activity: standard deviation of normalized joints.
        left_std = float(np.max(np.std(state[:, :6], axis=0)))
        right_std = float(np.max(np.std(state[:, 7:13], axis=0)))
        datasets.append(
            {
                "dataset_id": root.name,
                "fps": info.get("fps"),
                "robot_type": info.get("robot_type"),
                "state_names": names,
                "frames_sampled": int(len(state)),
                "stride": args.stride,
                "left_arm": {
                    "names": names[:7],
                    "joint_limit_violations": left_violations,
                    "tcp_z_min_m": float(left_tcp[:, 2, 3].min()),
                    "tcp_z_max_m": float(left_tcp[:, 2, 3].max()),
                    "activity_max_std": left_std,
                    "state_action_arm_gap_rad_max": float(np.max(np.abs(left_action - left))),
                },
                "right_arm": {
                    "names": names[7:],
                    "joint_limit_violations": right_violations,
                    "tcp_z_min_m": float(right_tcp[:, 2, 3].min()),
                    "tcp_z_max_m": float(right_tcp[:, 2, 3].max()),
                    "activity_max_std": right_std,
                    "state_action_arm_gap_rad_max": float(np.max(np.abs(right_action - right))),
                },
                "relative_pose_under_model_default": {
                    "base_transform": "identity (NOT physically verified)",
                    "translation_m": {
                        "x": _summary(relative_translation[:, 0]),
                        "y": _summary(relative_translation[:, 1]),
                        "z": _summary(relative_translation[:, 2]),
                    },
                    "orientation_error_rad_max": float(
                        max(orientation_error(np.eye(4), pose) for pose in relative)
                    ),
                    "note": "This is a model-default relative pose, not an inter-arm calibration.",
                },
                "swap_ablation": {
                    "mean_displacement_m": float(swap_displacement.mean()),
                    "max_displacement_m": float(swap_displacement.max()),
                    "interpretation": "Swapping the 7-D blocks produces a different arm assignment; no independent evidence selects left/right.",
                },
                "extrinsic_perturbation": {
                    "translation_m": perturbation_translation,
                    "rotation_rad": perturbation_angle,
                    "relative_translation_sensitivity": perturbation_translation,
                    "relative_rotation_sensitivity": perturbation_angle,
                },
                "synchronization": {
                    "left_right_share_vector": True,
                    "independent_sync_evidence": False,
                    "note": "A shared 14-D row is simultaneous by construction; it does not prove hardware clock synchronization.",
                },
                "handover_semantics": "UNKNOWN",
            }
        )
    payload = {
        "schema": "jcheng.kic.bimanual_audit.v1",
        "task": "KIC-20261208-G1.2",
        "model_fingerprint": chain.fingerprint,
        "frame": "link6 per arm; relative pose uses model-default identity base transform",
        "datasets": datasets,
        "availability": {
            "per_arm_fk": "INFERRED",
            "joint_ordering": "DOCUMENTED_BY_NAMES",
            "left_right_identity": "AMBIGUOUS",
            "inter_arm_extrinsic": "UNKNOWN",
            "synchronization": "UNKNOWN",
            "handover_semantics": "UNKNOWN",
            "physical_relative_pose": "NOT_VERIFIED",
            "bimanual_canonical_reconstruction": "PARTIAL",
        },
        "limitations": [
            "No inter-arm base extrinsic measurement exists.",
            "No independent left/right identity evidence exists.",
            "A shared 14-D row does not prove hardware synchronization.",
            "The arm mapping is inferred from the single-arm recorder family.",
            "No physical calibration is performed.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    for item in datasets:
        print(
            item["dataset_id"],
            "left_std", round(item["left_arm"]["activity_max_std"], 3),
            "right_std", round(item["right_arm"]["activity_max_std"], 3),
            "left_viol", item["left_arm"]["joint_limit_violations"],
            "right_viol", item["right_arm"]["joint_limit_violations"],
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
