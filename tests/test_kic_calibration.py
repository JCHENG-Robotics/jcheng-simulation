"""Synthetic calibration tests for KIC G1.1/G2R."""

from __future__ import annotations
import math

import os
from pathlib import Path

import numpy as np
import pytest

from jcheng_simulation_robots.kic_calibration import (
    fit_calibration,
    parameter_correlation,
    sign_search,
    synthetic_observations,
)
from jcheng_simulation_robots.kic_kinematics import KicChain


def _asset_paths() -> tuple[Path, Path] | None:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    arm = base / "piper_x_description.urdf"
    gripper = base / "piper_x_with_gripper_description.xacro"
    if not arm.is_file() or not gripper.is_file():
        return None
    return arm, gripper


pytestmark = pytest.mark.skipif(_asset_paths() is None, reason="pinned PiPER X asset bundle not installed")


@pytest.fixture(scope="module")
def chain() -> KicChain:
    arm, gripper = _asset_paths()  # type: ignore[misc]
    return KicChain.from_urdf(arm, gripper)


def test_recovers_identifiable_offsets_and_tcp(chain):
    observations, truth = synthetic_observations(chain, count=24, noise_m=1e-4, noise_rad=1e-4)
    result = fit_calibration(observations, chain, estimate_base=False)
    expected = np.asarray(list(truth[:6]) + list(truth[9:12]))
    assert result.rank == 9
    assert np.max(np.abs(result.parameters - expected)) < 5e-4
    assert result.covariance is not None
    correlation = parameter_correlation(result)
    assert correlation is not None
    assert np.allclose(np.diag(correlation), 1.0)


def test_base_and_tcp_are_gauge_coupled_without_orientation_diversity(chain):
    observations, _ = synthetic_observations(
        chain, count=24, noise_m=1e-4, noise_rad=1e-4, joint_span=0.0
    )
    result = fit_calibration(observations, chain, estimate_base=True)
    assert result.rank <= 6
    assert result.condition_number is not None
    assert result.condition_number > 1e8
    assert result.covariance is None


def test_orientation_diversity_separates_base_and_tcp(chain):
    observations, _ = synthetic_observations(chain, count=24, noise_m=1e-4, noise_rad=1e-4)
    result = fit_calibration(observations, chain, estimate_base=True)
    assert result.rank == 12
    assert result.condition_number is not None
    assert result.condition_number < 1e6


def test_robust_loss_handles_injected_outliers(chain):
    observations, truth = synthetic_observations(
        chain, count=32, noise_m=1e-4, noise_rad=1e-4, outlier_count=3
    )
    result = fit_calibration(observations, chain, estimate_base=False, robust_loss="huber", f_scale=1e-3)
    expected = np.asarray(list(truth[:6]) + list(truth[9:12]))
    assert np.max(np.abs(result.parameters - expected)) < 2e-3


def test_sign_search_prefers_the_injected_positive_convention(chain):
    observations, _ = synthetic_observations(chain, count=12, noise_m=1e-4, noise_rad=1e-4)
    ranking = sign_search(observations, chain, estimate_base=False, masks=range(8))
    assert ranking[0]["signs"] == [1, 1, 1, 1, 1, 1]
    assert ranking[0]["cost"] <= ranking[1]["cost"]


def test_so3_log_recovers_an_exact_half_turn():
    from jcheng_simulation_robots.kic_calibration import so3_log

    half_turn = np.diag([-1.0, -1.0, 1.0])  # pi about z, symmetric
    vector = so3_log(half_turn)
    assert np.linalg.norm(vector) == pytest.approx(np.pi)
    assert abs(vector[2]) == pytest.approx(np.pi)


def test_observation_information_uses_the_nominal_tcp():
    from jcheng_simulation_robots.kic_observation_design import _tcp_jacobian

    assets = _asset_paths()
    assert assets is not None
    chain = KicChain.from_urdf(*assets)
    zero = [0.0] * 6 + [0.05]
    link6 = _tcp_jacobian(chain, zero, tcp_offset_m=0.0)
    tool = _tcp_jacobian(chain, zero, tcp_offset_m=0.15)
    # A 150 mm tool adds the rotational lever arm, so the linear rows differ.
    assert np.linalg.norm(tool[:3, :] - link6[:3, :]) > 1e-3


def test_stacked_poses_raise_the_base_tcp_rank():
    from jcheng_simulation_robots.kic_uncertainty import base_tcp_coupling_rank

    assets = _asset_paths()
    assert assets is not None
    chain = KicChain.from_urdf(*assets)
    fixed = [np.array([0.0, 0.2, -0.2, 0.0, 0.1, 0.0, 0.05])]
    diverse = [
        np.array([j * 0.15, 0.2 + j * 0.05, -0.2, 0.1 * (-1) ** j, 0.1, j * 0.1, 0.05])
        for j in range(6)
    ]
    fixed_rank = base_tcp_coupling_rank(chain, fixed)["rank"]
    stacked_rank = base_tcp_coupling_rank(chain, diverse)["rank"]
    assert fixed_rank == 3
    assert stacked_rank > fixed_rank


def test_so3_log_keeps_tiny_rotations():
    from jcheng_simulation_robots.kic_calibration import so3_log

    tiny = 2.0 ** -26
    c, s = math.cos(tiny), math.sin(tiny)
    rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    vector = so3_log(rotation)
    assert np.linalg.norm(vector) > 0.0
    assert vector[2] == pytest.approx(tiny, rel=1e-6)
