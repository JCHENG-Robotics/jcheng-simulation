"""Focused checks for the simulated C5 feedback bounds."""

from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from gsh_c5 import EndEffectorXYFeedback  # noqa: E402


class CartesianJacobian:
    @staticmethod
    def mj_kinematics(model, data):
        pass

    @staticmethod
    def mj_comPos(model, data):
        pass

    @staticmethod
    def mj_jacBody(model, data, linear, angular, body):
        jacobian = 0.02 * np.eye(6)
        linear[:] = jacobian[:3]
        angular[:] = jacobian[3:]


def feedback_at(x, y, *, rotation=None):
    model = SimpleNamespace(
        nv=6,
        jnt_range=np.tile([-0.20, 0.20], (6, 1)),
        actuator_ctrlrange=np.tile([-0.12, 0.12], (6, 1)),
        opt=SimpleNamespace(timestep=0.001),
    )
    logger = SimpleNamespace(
        m=model, d=SimpleNamespace(
            xpos=np.array([[x, y, 0.0]]),
            xmat=None if rotation is None else np.array([rotation.ravel()]),
        ),
        mj=CartesianJacobian(), f=SimpleNamespace(ee=0),
    )
    reference = None if rotation is None else np.eye(3)
    return EndEffectorXYFeedback(logger, np.zeros(2), reference_rotation=reference)


def test_correction_is_zero_when_the_endpoint_is_aligned():
    feedback = feedback_at(0.0, 0.0)
    target = np.full(6, 0.05)
    assert feedback(target) == pytest.approx(target)


def test_saturation_bounds_joint_commands_and_prevents_outward_integration():
    feedback = feedback_at(-0.01, 0.01)
    target = np.array([0.11, 0.0, 0.02, 0.03, 0.04, 0.05])
    for _ in range(20):
        assert feedback(target) == pytest.approx([0.12, -0.04, 0.02, 0.03, 0.04, 0.05])
    assert feedback.integral == pytest.approx(np.zeros(2))
    assert feedback.measurements["xy_limit_steps"] == 20
    assert feedback.measurements["joint_limit_steps"] == 20
    assert feedback.measurements["peak_applied_joint_correction_rad"] == pytest.approx(0.04)


def test_pitch_correction_opposes_world_y_error_and_stays_bounded():
    angle = np.radians(8)
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    feedback = feedback_at(0, 0, rotation=rotation)

    for _ in range(10):
        assert feedback(np.zeros(6)) == pytest.approx([0, 0, 0, 0, -0.04, 0])
    assert feedback.pitch_integral == pytest.approx(0)
    assert feedback.measurements["pitch_limit_steps"] == 10
    assert feedback.measurements["peak_pitch_correction_rad"] == pytest.approx(np.radians(2))


def test_pitch_feedback_ignores_pure_world_z_rotation():
    angle = np.radians(8)
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    feedback = feedback_at(0, 0, rotation=rotation)

    assert feedback(np.zeros(6)) == pytest.approx(np.zeros(6))
    assert feedback.measurements["pitch_limit_steps"] == 0
