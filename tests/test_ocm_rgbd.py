"""Regression coverage for image-only object pose and fail-closed observations."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_rgbd import Intrinsics, MARKERS, estimate, rigid_fit


def test_rigid_fit_recovers_child_to_camera_transform():
    local = np.array([point for _, point in MARKERS["tray"]])
    rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    shift = np.array([0.01, -0.02, 0.42])
    result, residual = rigid_fit(local, local @ rotation.T + shift)
    np.testing.assert_allclose(result[:3, :3], rotation, atol=1e-12)
    np.testing.assert_allclose(result[:3, 3], shift, atol=1e-12)
    assert residual < 1e-12


def test_registered_depth_is_required_for_pose():
    camera = Intrinsics(20, 10, 50)
    assert estimate(np.zeros((10, 20, 3)), np.full((10, 20), 0.5),
                    camera, MARKERS["tray"]) is None
    assert estimate(np.full((10, 20, 3), 255), np.full((10, 20), np.nan),
                    camera, MARKERS["tray"]) is None
