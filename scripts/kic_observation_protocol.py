#!/usr/bin/env python3
"""KIC-20261208-G1.1: synthetic observability of candidate K2 protocols."""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402
from jcheng_simulation_robots.kic_observation_design import (  # noqa: E402
    ObservationProtocol,
    assess_protocol,
)


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    protocols = [
        ObservationProtocol("minimal", 6, 0.15, 1e-3, 5e-3),
        ObservationProtocol("standard", 20, 0.30, 5e-4, 2e-3),
        ObservationProtocol("high_confidence", 50, 0.40, 2e-4, 1e-3),
        ObservationProtocol("minimal_position_only", 6, 0.15, 1e-3, 5e-3, use_orientation=False),
        ObservationProtocol("minimal_orientation_only", 6, 0.15, 1e-3, 5e-3, use_position=False),
    ]
    results = [assess_protocol(chain, protocol, seed=20261208) for protocol in protocols]
    payload = {
        "schema": "jcheng.kic.observation_protocol.v1",
        "task": "KIC-20261208-G1.1",
        "synthetic_only": True,
        "real_observation": False,
        "model_fingerprint": chain.fingerprint,
        "parameter_count": 9,
        "protocols": results,
        "admission": {
            "minimal": "rank 9 and condition < 1e6 and joint sigma below the angular tolerance and TCP sigma below the metric tolerance",
            "standard": "same, with tighter noise and pose diversity",
            "high_confidence": "same, intended for held-out validation and independent physical calibration",
        },
        "notes": [
            "Synthetic candidate poses are not safe executable trajectories.",
            "Information rank is necessary but not sufficient for physical calibration.",
            "The minimal protocols are expected to expose missing position or orientation information.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    for item in results:
        print(item["protocol_id"], "rank", item["rank"], "cond", item["condition_number"], "joint_sigma_rad", item["max_joint_sigma_rad"], "tcp_sigma_m", item["max_tcp_sigma_m"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
