#!/usr/bin/env python3
"""KIC-20261208-G1.1: sensitivity, gauge coupling and bounded uncertainty.

Offline only.  The Monte Carlo inputs are declared sensitivity scales, not
physical calibration covariances.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_uncertainty.py \
      --reconstruction /path/to/1127-20-reconstruction \
      --out evidence/20261208_kic_g11/uncertainty.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402
from jcheng_simulation_robots.kic_uncertainty import (  # noqa: E402
    base_tcp_coupling_rank,
    monte_carlo_tcp,
    pose_jacobian,
    tcp_candidate_differences,
)


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconstruction", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--samples", type=int, default=300)
    args = parser.parse_args()
    source = Path(args.reconstruction)
    manifest = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
    data = np.load(source / "canonical_trajectories.npz")
    states = []
    for episode in manifest["episodes"]:
        states.append(np.asarray(data[f"{episode['episode_id']}_state"], dtype=np.float64))
    states = np.concatenate(states)
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    sampled = states[:: max(1, len(states) // 200)]
    translation_norms = []
    rotation_norms = []
    for state in sampled:
        jac = pose_jacobian(chain, state)
        # Linear rows are m/rad, angular rows are rad/rad: never mix them in a
        # "translation" metric or a joint-angle sigma becomes millimetres.
        translation_norms.append(np.linalg.norm(jac[:3, :], axis=0).tolist())
        rotation_norms.append(np.linalg.norm(jac[3:, :], axis=0).tolist())
    translation_norms = np.asarray(translation_norms)
    rotation_norms = np.asarray(rotation_norms)
    coupling = base_tcp_coupling_rank(chain, sampled[0], tcp_offset=0.15)
    monte_carlo = {
        f"{sigma_deg:g}deg": monte_carlo_tcp(
            chain,
            states,
            sigma_rad=math.radians(sigma_deg),
            samples=args.samples,
            seed=20261208 + int(sigma_deg * 100),
        )
        for sigma_deg in (0.25, 0.5, 1.0, 2.0)
    }
    tcp = tcp_candidate_differences(chain, states)
    payload = {
        "schema": "jcheng.kic.uncertainty.v1",
        "task": "KIC-20261208-G1.1",
        "dataset_fingerprint": manifest["dataset_fingerprint"]["fingerprint"],
        "mapping_fingerprint": manifest["mapping"]["fingerprint"],
        "mapping_applicability": manifest["mapping"]["applicability"],
        "state_samples": int(len(states)),
        "jacobian_samples": int(len(sampled)),
        "joint_sensitivity_per_degree": {
            name: {
                "median_translation_m": float(np.median(translation_norms[:, index]) * math.radians(1.0)),
                "max_translation_m": float(np.max(translation_norms[:, index]) * math.radians(1.0)),
                "median_rotation_rad": float(np.median(rotation_norms[:, index]) * math.radians(1.0)),
                "max_rotation_rad": float(np.max(rotation_norms[:, index]) * math.radians(1.0)),
            }
            for index, name in enumerate(("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"))
        },
        "base_tcp_coupling": coupling,
        "monte_carlo": monte_carlo,
        "tcp_candidates": tcp,
        "uncertainty_type": "DECLARED_SENSITIVITY_RANGE_AND_GAUGE_ANALYSIS",
        "probability_model": False,
        "limitations": [
            "No physical calibration covariance exists.",
            "The Monte Carlo scales are declared sensitivity values, not measured distributions.",
            "The base/TCP gauge result is structural for position-only observations.",
            "The historical states themselves use an inferred mapping.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(
        json.dumps(
            {
                "coupling_rank": coupling["rank"],
                "monte_carlo_1deg_p95_m": monte_carlo["1deg"]["translation_p95_m"],
                "tcp_0.1425_vs_0.15_median_m": tcp["pairwise_m"]["0.1425_vs_0.1500"]["median"],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
