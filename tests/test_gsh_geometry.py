"""Regression checks for the GSH scene-geometry helpers.

These tests exercise pure string/geometry functions only; MuJoCo is not
imported, so they run in the standard CI image.
"""

from __future__ import annotations

import math
from pathlib import Path
import re
import sys

import pytest

# The contract CI job does not install numpy; MuJoCo and numpy are only needed
# for the physical probes, not for the geometry helpers under test.
np = pytest.importorskip("numpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import gsh_lab  # noqa: E402


def _quat_normal(quat: str) -> np.ndarray:
    w, x, y, z = (float(v) for v in quat.split())
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )
    return rotation @ np.array([0.0, 0.0, 1.0])


def test_minjerk_selects_the_quintic_and_minsnap_the_septic():
    assert gsh_lab.PROFILE_ORDERS == {"minjerk": 3, "minsnap": 4}
    # The quintic minimum-jerk polynomial has zero endpoint acceleration; the
    # cubic does not. Compare the numerical second difference near s = 0.
    h = 1e-4
    quintic = gsh_lab.s_curve(3 * h, 3) - 2 * gsh_lab.s_curve(2 * h, 3) + gsh_lab.s_curve(h, 3)
    cubic = gsh_lab.s_curve(3 * h, 2) - 2 * gsh_lab.s_curve(2 * h, 2) + gsh_lab.s_curve(h, 2)
    assert abs(quintic) < 1e-9
    assert abs(cubic) > 1e-8
    assert gsh_lab.s_curve(0.5, 3) == 0.5


def test_centering_wings_tilt_out_of_the_pad_plane():
    xml = gsh_lab._centering_xml(20.0, 0.3)
    quats = re.findall(r'quat="([^"]+)"', xml)
    assert len(quats) == 2
    normals = [_quat_normal(q) for q in quats]
    for normal in normals:
        # Tilted out of the pad plane: the pad normal is (0, 0, 1).
        np.testing.assert_allclose(abs(normal[2]), math.cos(math.radians(20.0)), atol=1e-6)
        assert abs(normal[0]) > 0.3
    # The two wings mirror each other rather than being coplanar.
    assert not np.allclose(normals[0], normals[1])
    for quat in quats:
        _, _, y, z = (float(v) for v in quat.split())
        assert abs(z) < 1e-9  # rotation about the in-plane y axis only
        assert abs(y) > 0.1


def test_tray_yaw_is_written_into_the_body_quaternion():
    flat = gsh_lab.tray_xml(mu=0.3, x=0.34, y=0.0)
    assert re.search(r'pos="0\.34 0\.0 0" quat="1\.0* 0 0 0\.0*"', flat)
    rotated = gsh_lab.tray_xml(mu=0.3, x=0.34, y=0.0, yaw_deg=15.0)
    match = re.search(r'quat="([^"]+)"', rotated)
    assert match is not None
    w, _, y, z = (float(v) for v in match.group(1).split())
    np.testing.assert_allclose(w, math.cos(math.radians(7.5)), atol=1e-6)
    np.testing.assert_allclose(z, math.sin(math.radians(7.5)), atol=1e-6)
    assert abs(y) < 1e-12
    # The unrotated and rotated scenes must not be byte-identical.
    assert flat != rotated


def test_clamp_force_override_changes_the_joint_side_limit_too():
    text = gsh_lab.build_model_text(gsh_lab.SceneConfig(close_forcerange=40.0))
    joint = re.search(r'<joint name="gripper"[^>]*actuatorfrcrange="([^"]+)"', text)
    assert joint is not None
    assert joint.group(1) == "-40 40"
    actuator = re.search(r'<position name="act_gripper"[^>]*forcerange="([^"]+)"', text)
    assert actuator is not None
    assert actuator.group(1) == "-40.0 40.0"


def test_unloaded_scene_omits_the_tray():
    loaded = gsh_lab.build_model_text(gsh_lab.SceneConfig())
    unloaded = gsh_lab.build_model_text(gsh_lab.SceneConfig(include_tray=False))
    assert 'body name="dtc_tray"' in loaded
    assert 'body name="dtc_tray"' not in unloaded


def test_motion_smoothing_does_not_invent_acceleration():
    # Constant velocity must stay constant: zero padding would add a ramp.
    trace = [
        {"ee_lin_vel": [0.1, 0.0, 0.0], "ee_pos": [0.001 * k, 0.0, 0.0], "t": 0.001 * k}
        for k in range(400)
    ]
    stats = gsh_lab.motion_stats(trace, 0.001, smooth_ms=50.0)
    assert stats["peak_accel_mm_s2"] < 1.0
    assert stats["peak_jerk_mm_s3"] < 100.0
