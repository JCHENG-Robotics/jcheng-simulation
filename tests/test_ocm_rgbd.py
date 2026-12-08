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


def test_shared_camera_uses_joint_residual_and_rejects_split_observations():
    from types import SimpleNamespace

    from ocm_mujoco import select_view_pair

    def observation(residual):
        return (np.eye(4), SimpleNamespace(residual_m=residual))

    tray = {"side": observation(0.0003), "top": observation(0.0001)}
    slot = {"side": observation(0.0001), "top": observation(0.0005)}
    assert select_view_pair(tray, slot, require_common_view=False) == ("top", "side")
    assert select_view_pair(tray, slot, require_common_view=True) == ("side", "side")
    assert select_view_pair({"top": tray["top"]}, {"side": slot["side"]}, require_common_view=True) is None
