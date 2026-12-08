#!/usr/bin/env python3
"""KIC-20261208-G1: independent reference FK from the pinned URDF.

This script touches no device, starts no engine and publishes no ROS message.
It parses the vendor URDF/xacro and evaluates fixed, reproducible joint
configurations.  The output is evidence, not a motion plan.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_reference_fk.py \
      --out evidence/20261208_kic/reference_fk.json
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import (  # noqa: E402
    KicChain,
    deterministic_configurations,
)


def _default_assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _pose_payload(pose: np.ndarray) -> dict[str, object]:
    return {
        "translation_m": [float(value) for value in pose[:3, 3]],
        "rotation": [[float(value) for value in row] for row in pose[:3, :3]],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--out", required=True)
    parser.add_argument("--states", default=None, help="optional canonical states JSON")
    args = parser.parse_args()
    arm_default, gripper_default = _default_assets()
    arm = Path(args.arm_urdf) if args.arm_urdf else arm_default
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else gripper_default
    if not arm.is_file() or not gripper.is_file():
        print(f"missing pinned model under {arm.parent}", file=sys.stderr)
        return 2
    chain = KicChain.from_urdf(arm, gripper)
    configs = deterministic_configurations(chain)
    payload: dict[str, object] = {
        "schema": "jcheng.kic.reference_fk.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "model": {
            "arm_urdf": str(arm),
            "gripper_xacro": str(gripper),
            "fingerprint": chain.fingerprint,
            "root": chain.root,
            "joints": chain.limits(),
        },
        "configurations": {},
    }
    links = ("base_link", "link1", "link2", "link3", "link4", "link5", "link6", "flange_link", "gripper_base")
    for name, values in configs.items():
        poses = chain.forward(values)
        item: dict[str, object] = {
            "q": {joint: float(value) for joint, value in sorted(values.items())},
            "links": {link: _pose_payload(poses[link]) for link in links if link in poses},
            "gripper": chain.gripper_observation(poses),
        }
        payload["configurations"][name] = item
    if args.states:
        historical = json.loads(Path(args.states).read_text(encoding="utf-8"))
        for index, state in enumerate(historical["states"]):
            values = {name: float(state[i]) for i, name in enumerate(("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"))}
            poses = chain.forward(values)
            payload["configurations"][f"historical_{index:04d}"] = {
                "q": values,
                "links": {link: _pose_payload(poses[link]) for link in links if link in poses},
                "gripper": chain.gripper_observation(poses),
                "frame_id": historical.get("frame_ids", [None] * len(historical["states"]))[index],
            }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(chain.fingerprint)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
