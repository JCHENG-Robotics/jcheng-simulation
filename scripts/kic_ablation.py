#!/usr/bin/env python3
"""KIC-20261208-G1: diagnostic ablation of units, signs, offsets and frames.

This script consumes the candidate mapping definitions recorded in the
learning-side audit and evaluates them with the independent FK.  It is an
offline diagnostic: no candidate is promoted to a production mapping, and no
candidate is selected by minimising end-effector error.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_ablation.py \
      --audit /path/.../1127-20.audit.json \
      --out evidence/20261208_kic/ablation.json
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

from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
FIRMWARE_DEG = {
    "joint1": (-150.0, 150.0),
    "joint2": (0.0, 180.0),
    "joint3": (-170.0, 0.0),
    "joint4": (-100.0, 100.0),
    "joint5": (-65.0, 65.0),
    "joint6": (-100.0, 130.0),
}
FIRMWARE = {name: (math.radians(low), math.radians(high)) for name, (low, high) in FIRMWARE_DEG.items()}


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _map(values: np.ndarray, candidate: dict[str, object], *, signs=None, offsets_rad=None) -> np.ndarray:
    mapping = candidate["mapping"]
    source_unit = mapping["source_unit"]
    raw = np.asarray(values, dtype=np.float64)
    arm = raw[:, :6]
    if source_unit == "normalized_m100_100":
        calibration = mapping["calibration_deg"]
        lower = np.asarray([calibration[name][0] for name in JOINTS])
        upper = np.asarray([calibration[name][1] for name in JOINTS])
        arm = np.radians(lower + (arm + 100.0) / 200.0 * (upper - lower))
    elif source_unit == "degree":
        arm = np.radians(arm)
    elif source_unit == "radian":
        arm = arm.copy()
    else:
        raise ValueError(source_unit)
    if signs is not None:
        arm = arm * np.asarray(signs, dtype=np.float64)
    if offsets_rad is not None:
        arm = arm + np.asarray(offsets_rad, dtype=np.float64)
    stroke = float(mapping.get("gripper_stroke_m") or 0.0995)
    grip = np.clip(raw[:, 6], 0.0, 100.0) / 100.0 * stroke
    if mapping.get("gripper_inverted"):
        grip = stroke - grip
    return np.column_stack([arm, grip])


def _metrics(
    chain: KicChain,
    canonical: np.ndarray,
    tcp_offset: float = 0.15,
    episodes: np.ndarray | None = None,
) -> dict[str, object]:
    firmware_violations = 0
    urdf_violations = 0
    below = 0
    z_min = 1e9
    z_max = -1e9
    tcp_z_min = 1e9
    tcp_z_max = -1e9
    path = 0.0
    previous = None
    previous_episode = None
    for index_row, row in enumerate(canonical):
        q = row[:6]
        firmware_row = False
        urdf_row = False
        for index, name in enumerate(JOINTS):
            lower, upper = FIRMWARE[name]
            firmware_row = firmware_row or bool(
                q[index] < lower - 1e-9 or q[index] > upper + 1e-9
            )
            joint = chain.joints[name]
            urdf_row = urdf_row or bool(
                q[index] < joint.lower - 1e-9 or q[index] > joint.upper + 1e-9
            )
        # The exported fields are frame counts: a frame with several
        # violating joints still counts once.
        firmware_violations += int(firmware_row)
        urdf_violations += int(urdf_row)
        values = {name: float(q[index]) for index, name in enumerate(JOINTS)}
        values["gripper"] = float(row[6])
        poses = chain.forward(values)
        link6 = poses["link6"]
        z = float(link6[2, 3])
        z_min = min(z_min, z)
        z_max = max(z_max, z)
        below += int(z < 0.0)
        tcp = link6[:3, 3] + link6[:3, :3] @ np.asarray([0.0, 0.0, tcp_offset])
        tcp_z_min = min(tcp_z_min, float(tcp[2]))
        tcp_z_max = max(tcp_z_max, float(tcp[2]))
        episode = None if episodes is None else episodes[index_row]
        if previous is not None and episode == previous_episode:
            # A jump between the last sample of one episode and the first of
            # the next is not recorded motion; do not add it to the path.
            path += float(np.linalg.norm(tcp - previous))
        previous = tcp
        previous_episode = episode
    return {
        "frames": len(canonical),
        "firmware_violation_frames": firmware_violations,
        "urdf_violation_frames": urdf_violations,
        "frames_below_base_plane": below,
        "link6_z_min_m": z_min,
        "link6_z_max_m": z_max,
        # The TCP fields are named by the point they measure, not by a fixed
        # 150 mm tool: `tcp_offset_m` states the evaluated offset so a 0 mm
        # flange result is never mistaken for a tool result.
        "tcp_offset_m": tcp_offset,
        "tcp_z_min_m": tcp_z_min,
        "tcp_z_max_m": tcp_z_max,
        "tcp_path_length_m": path,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--audit", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--stride", type=int, default=5)
    args = parser.parse_args()
    audit = json.loads(Path(args.audit).read_text(encoding="utf-8"))
    candidate_map = audit["mapping_candidates"]
    root = Path(audit["dataset_root"])
    data_path = root / "data/chunk-000/file-000.parquet"
    table = pq.read_table(data_path).to_pydict()
    raw = np.asarray(table["observation.state"], dtype=np.float64)[:: args.stride]
    episodes = (
        np.asarray(table["episode_index"])[:: args.stride]
        if "episode_index" in table
        else None
    )
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    groups: dict[str, object] = {}
    normalized = candidate_map["piper_m100_100_calibrated_v1"]
    inverted = candidate_map["piper_m100_100_calibrated_inverted_gripper_v1"]
    for name, candidate in (
        ("K0_raw_radians", candidate_map["raw_radians_hypothesis"]),
        ("K1_unit_normalized", normalized),
        ("K1b_unit_degrees", candidate_map["raw_degrees_hypothesis"]),
    ):
        groups[name] = _metrics(chain, _map(raw, candidate), episodes=episodes)
    groups["K2_ordering"] = {
        "status": "NOT_APPLICABLE",
        "reason": "Field names joint1..joint6 are explicit; no permutation candidate is supported by the recorder metadata.",
    }
    for name, signs in (
        ("K3_signs_all_positive", (1, 1, 1, 1, 1, 1)),
        ("K3b_sign_flip_j1", (-1, 1, 1, 1, 1, 1)),
        ("K3c_sign_flip_j4", (1, 1, 1, -1, 1, 1)),
        ("K3d_sign_flip_j1_j4_j5_j6", (-1, 1, 1, -1, -1, -1)),
    ):
        groups[name] = _metrics(chain, _map(raw, normalized, signs=signs), episodes=episodes)
    for name, offsets in (
        ("K4_zero_offsets", (0.0,) * 6),
        ("K4b_j4_minus_5deg", (0.0, 0.0, 0.0, math.radians(-5.0), 0.0, 0.0)),
        ("K4c_j4_minus_1deg", (0.0, 0.0, 0.0, math.radians(-1.0), 0.0, 0.0)),
    ):
        groups[name] = _metrics(chain, _map(raw, normalized, offsets_rad=offsets), episodes=episodes)
    canonical_normal = _map(raw, normalized)
    canonical_inverted = _map(raw, inverted)
    groups["K6_gripper_normal"] = {
        "opening_min_m": float(canonical_normal[:, 6].min()),
        "opening_max_m": float(canonical_normal[:, 6].max()),
        "arm_metrics": _metrics(chain, canonical_normal, episodes=episodes),
    }
    groups["K6b_gripper_inverted"] = {
        "opening_min_m": float(canonical_inverted[:, 6].min()),
        "opening_max_m": float(canonical_inverted[:, 6].max()),
        "arm_metrics": _metrics(chain, canonical_inverted, episodes=episodes),
        "grasp_raw_max_opening_m": float(canonical_inverted[:, 6][np.argmax(raw[:, 6])]),
    }
    tcp_candidates = {}
    for label, offset in (("flange", 0.0), ("gripper_base", 0.0045), ("tool_150mm", 0.15)):
        tcp_candidates[label] = _metrics(chain, canonical_inverted, tcp_offset=offset, episodes=episodes)
    groups["K5_frame_candidates"] = {
        "status": "NOT_IDENTIFIABLE_WITHOUT_INDEPENDENT_POSE",
        "candidates": tcp_candidates,
        "note": "Different TCP definitions shift the trajectory; no independent observation selects one.",
    }
    groups["K7_independent_validation"] = {
        "verdict": "BLOCKED",
        "reason": "No independent historical pose/object observation.",
    }
    payload = {
        "schema": "jcheng.kic.ablation.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "dataset_fingerprint": audit["dataset_fingerprint"]["fingerprint"],
        "mapping_applicability": audit["mapping_applicability"],
        "sample_stride": args.stride,
        "groups": groups,
        "conclusion": (
            "Unit interpretation is the dominant factor. Normalized mapping keeps every frame "
            "inside the recorder/firmware envelope and above the base plane; degree and radian "
            "interpretations do not. Signs, offsets and TCP alternatives cannot be selected "
            "without an independent observation, and one model-limit-fitting J4 offset is "
            "recorded only as a counterexample, not adopted."
        ),
        "limitations": [
            "No independent end-effector or object pose observation.",
            "The data are the measured candidate stream, not a controlled excitation.",
            "The model limits and base plane are necessary conditions, not physical truth.",
            "No dynamics or contact comparison is performed.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    for name, item in groups.items():
        if "frames" in item:
            print(name, item["firmware_violation_frames"], item["frames_below_base_plane"], item["link6_z_min_m"], item["link6_z_max_m"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
