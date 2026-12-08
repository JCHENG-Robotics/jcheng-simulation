#!/usr/bin/env python3
"""KIC-20261208-G1.1: synthetic calibration recovery and gauge evidence.

This is a synthetic experiment.  It does not use a real observation and does
not write any candidate calibration back to a model or controller.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_calibration_synthetic.py \
      --out evidence/20261208_kic_g11/calibration_synthetic.json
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

from jcheng_simulation_robots.kic_calibration import (  # noqa: E402
    fit_calibration,
    parameter_correlation,
    sign_search,
    synthetic_observations,
)
from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _recovery(result, truth: np.ndarray, estimate_base: bool) -> dict[str, object]:
    expected = truth if estimate_base else np.asarray(list(truth[:6]) + list(truth[9:12]))
    error = result.parameters - expected
    return {
        "names": list(result.parameter_names),
        "truth": expected.tolist(),
        "estimate": result.parameters.tolist(),
        "error": error.tolist(),
        "max_abs_error": float(np.max(np.abs(error))),
        "rank": result.rank,
        "condition_number": result.condition_number,
        "covariance_available": result.covariance is not None,
        "singular_values": result.singular_values.tolist(),
        "cost": result.cost,
        "residual_count": result.residual_count,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    arm, gripper = _assets()
    chain = KicChain.from_urdf(arm, gripper)
    payload: dict[str, object] = {
        "schema": "jcheng.kic.calibration_synthetic.v1",
        "task": "KIC-20261208-G1.1",
        "synthetic_only": True,
        "real_observation": False,
        "model_fingerprint": chain.fingerprint,
        "cases": {},
    }

    observations, truth = synthetic_observations(chain, seed=20261208, count=24, noise_m=1e-4, noise_rad=1e-4)
    identifiable = fit_calibration(observations, chain, estimate_base=False)
    payload["cases"]["identifiable_fixed_base"] = _recovery(identifiable, truth, False)
    correlation = parameter_correlation(identifiable)
    if correlation is not None:
        off_diagonal = correlation - np.eye(correlation.shape[0])
        payload["cases"]["identifiable_fixed_base"]["max_abs_correlation"] = float(
            np.max(np.abs(off_diagonal))
        )

    gauge = fit_calibration(observations, chain, estimate_base=True)
    payload["cases"]["base_tcp_full_diversity"] = _recovery(gauge, truth, True)
    payload["cases"]["base_tcp_full_diversity"]["interpretation"] = (
        "With varied end-effector orientations, base and TCP translations are "
        "separated in this synthetic set. This is a synthetic identifiability "
        "result, not a physical calibration."
    )
    fixed_obs, fixed_truth = synthetic_observations(
        chain, seed=20261212, count=20, noise_m=1e-4, noise_rad=1e-4, joint_span=0.0
    )
    fixed = fit_calibration(fixed_obs, chain, estimate_base=True)
    payload["cases"]["base_tcp_fixed_pose"] = _recovery(fixed, fixed_truth, True)
    payload["cases"]["base_tcp_fixed_pose"]["interpretation"] = (
        "A single end-effector orientation leaves base and TCP translation "
        "gauge-coupled; the low residual is not a calibration success."
    )

    outlier_obs, outlier_truth = synthetic_observations(
        chain, seed=20261209, count=32, noise_m=1e-4, noise_rad=1e-4, outlier_count=3
    )
    robust = fit_calibration(
        outlier_obs, chain, estimate_base=False, robust_loss="huber", f_scale=1e-3
    )
    payload["cases"]["outlier_robust"] = _recovery(robust, outlier_truth, False)

    poor_obs, poor_truth = synthetic_observations(
        chain, seed=20261210, count=20, noise_m=1e-4, noise_rad=1e-4, joint_span=0.0
    )
    poor = fit_calibration(poor_obs, chain, estimate_base=False)
    payload["cases"]["poor_excitation"] = _recovery(poor, poor_truth, False)
    payload["cases"]["poor_excitation"]["interpretation"] = (
        "A narrow joint span does not provide enough independent excitation; "
        "do not treat the low residual as parameter accuracy."
    )

    short_obs, _ = synthetic_observations(chain, seed=20261211, count=6, noise_m=1e-4, noise_rad=1e-4)
    ranking = sign_search(short_obs, chain, estimate_base=False, masks=range(8))
    payload["cases"]["sign_search"] = {
        "candidates": len(ranking),
        "top": ranking[:5],
        "winner_is_positive": ranking[0].get("signs") == [1, 1, 1, 1, 1, 1],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(
        json.dumps(
            {
                "identifiable_max_error": payload["cases"]["identifiable_fixed_base"]["max_abs_error"],
                "gauge_full_rank": payload["cases"]["base_tcp_full_diversity"]["rank"],
                "gauge_fixed_rank": payload["cases"]["base_tcp_fixed_pose"]["rank"],
                "gauge_fixed_condition": payload["cases"]["base_tcp_fixed_pose"]["condition_number"],
                "outlier_max_error": payload["cases"]["outlier_robust"]["max_abs_error"],
                "poor_rank": payload["cases"]["poor_excitation"]["rank"],
                "sign_winner": payload["cases"]["sign_search"]["winner_is_positive"],
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
