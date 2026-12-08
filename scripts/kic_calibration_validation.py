#!/usr/bin/env python3
"""KIC-20261208-G1.2: semantic and robustness validation of the calibration solver.

The G1.1 headline `4.9e-4` and `3.4e-4` are mixed-unit maxima.  This script
separates joint-offset radian errors from TCP metre errors, checks covariance
coverage, multi-start consistency, robust-loss sensitivity and held-out error.
Synthetic only; no physical calibration is claimed.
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

from jcheng_simulation_robots.kic_calibration import (  # noqa: E402
    calibration_residuals,
    fit_calibration,
    synthetic_observations,
)
from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _errors(observations, chain, parameters) -> dict[str, float]:
    residual = calibration_residuals(parameters, observations, chain, estimate_base=False)
    blocks = residual.reshape(len(observations), 6)
    position = np.linalg.norm(blocks[:, :3], axis=1)
    orientation = np.linalg.norm(blocks[:, 3:], axis=1)
    return {
        "position_rmse_m": float(np.sqrt(np.mean(position**2))),
        "position_max_m": float(position.max()),
        "orientation_rmse_rad": float(np.sqrt(np.mean(orientation**2))),
        "orientation_max_rad": float(orientation.max()),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    parser.add_argument("--trials", type=int, default=10)
    args = parser.parse_args()
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    truth = np.asarray([0.01, -0.02, 0.015, -0.01, 0.008, -0.012, 0.0, 0.0, 0.15])
    joint_errors = []
    tcp_errors = []
    standardized = []
    trial_rows = []
    for trial in range(args.trials):
        observations, _ = synthetic_observations(
            chain, seed=20261208 + trial, count=24, noise_m=2e-4, noise_rad=2e-4
        )
        result = fit_calibration(observations, chain, estimate_base=False)
        error = result.parameters - truth
        joint_errors.extend(np.abs(error[:6]).tolist())
        tcp_errors.extend(np.abs(error[6:]).tolist())
        if result.covariance is not None:
            sigma = np.sqrt(np.maximum(np.diag(result.covariance), 1e-30))
            standardized.extend((error / sigma).tolist())
        trial_rows.append(
            {
                "trial": trial,
                "joint_error_rad_max": float(np.max(np.abs(error[:6]))),
                "tcp_error_m_max": float(np.max(np.abs(error[6:]))),
                "rank": result.rank,
                "condition_number": result.condition_number,
                "covariance_available": result.covariance is not None,
            }
        )
    # Multi-start consistency on one fixed observation set.
    observations, _ = synthetic_observations(chain, seed=20261230, count=24, noise_m=2e-4, noise_rad=2e-4)
    rng = np.random.default_rng(20261231)
    starts = [np.zeros(9)]
    for _ in range(4):
        start = np.zeros(9)
        start[:6] = rng.uniform(-0.01, 0.01, 6)
        start[6:] = rng.uniform(-0.005, 0.005, 3)
        starts.append(start)
    multi = []
    for index, start in enumerate(starts):
        result = fit_calibration(observations, chain, estimate_base=False, initial=start)
        multi.append({"start": index, "parameters": result.parameters.tolist(), "cost": result.cost})
    multi_array = np.asarray([item["parameters"] for item in multi])
    multi_spread = np.max(multi_array, axis=0) - np.min(multi_array, axis=0)
    # Robust-loss sensitivity with outliers.
    outlier_observations, _ = synthetic_observations(
        chain, seed=20261232, count=32, noise_m=2e-4, noise_rad=2e-4, outlier_count=5
    )
    robust = {}
    for loss in ("linear", "huber", "soft_l1"):
        result = fit_calibration(
            outlier_observations,
            chain,
            estimate_base=False,
            robust_loss=loss,
            f_scale=1e-3,
        )
        error = result.parameters - truth
        robust[loss] = {
            "joint_error_rad_max": float(np.max(np.abs(error[:6]))),
            "tcp_error_m_max": float(np.max(np.abs(error[6:]))),
            "cost": result.cost,
        }
    # Held-out validation: fit 16, evaluate 8.
    all_observations, _ = synthetic_observations(chain, seed=20261233, count=32, noise_m=2e-4, noise_rad=2e-4)
    train, holdout = all_observations[:16], all_observations[16:]
    held = fit_calibration(train, chain, estimate_base=False)
    held_errors = _errors(holdout, chain, held.parameters)
    standardized_array = np.asarray(standardized) if standardized else np.zeros(0)
    payload = {
        "schema": "jcheng.kic.calibration_validation.v1",
        "task": "KIC-20261208-G1.2",
        "synthetic_only": True,
        "real_observation": False,
        "trials": args.trials,
        "noise": {"position_sigma_m": 2e-4, "orientation_sigma_rad": 2e-4},
        "parameter_specific_error": {
            "joint_zero_offset_rad": {
                "mean_abs": float(np.mean(joint_errors)),
                "max_abs": float(np.max(joint_errors)),
                "p95_abs": float(np.percentile(joint_errors, 95)),
            },
            "tcp_offset_m": {
                "mean_abs": float(np.mean(tcp_errors)),
                "max_abs": float(np.max(tcp_errors)),
                "p95_abs": float(np.percentile(tcp_errors, 95)),
            },
            "note": "The G1.1 4.9e-4 mixed maximum is primarily a joint radian error; do not label it metres.",
        },
        "covariance_coverage": {
            "standardized_samples": int(len(standardized_array)),
            "within_1sigma": float(np.mean(np.abs(standardized_array) <= 1.0)) if len(standardized_array) else None,
            "within_2sigma": float(np.mean(np.abs(standardized_array) <= 2.0)) if len(standardized_array) else None,
            "within_3sigma": float(np.mean(np.abs(standardized_array) <= 3.0)) if len(standardized_array) else None,
            "interpretation": "Coverage is empirical synthetic coverage; values far from 0.68/0.95/0.997 indicate an over/under-confident covariance.",
        },
        "multi_start": {
            "starts": len(multi),
            "cost_min": float(min(item["cost"] for item in multi)),
            "cost_max": float(max(item["cost"] for item in multi)),
            "max_parameter_spread": multi_spread.tolist(),
            "max_joint_spread_rad": float(np.max(multi_spread[:6])),
            "max_tcp_spread_m": float(np.max(multi_spread[6:])),
            "consistent": bool(np.max(multi_spread[:6]) < 1e-3 and np.max(multi_spread[6:]) < 1e-3),
        },
        "robust_loss": robust,
        "held_out": {
            "train_poses": len(train),
            "holdout_poses": len(holdout),
            **held_errors,
        },
        "trials_detail": trial_rows,
        "limitations": [
            "Synthetic observations, not a physical calibration.",
            "Covariance coverage is limited by the small synthetic trial count.",
            "The model is the same URDF used to generate the observations; model mismatch is not tested here.",
            "No candidate parameters were applied to a model or controller.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(json.dumps({k: payload[k] for k in ("parameter_specific_error", "covariance_coverage", "multi_start", "robust_loss", "held_out")}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
