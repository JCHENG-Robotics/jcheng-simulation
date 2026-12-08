"""Check leveling chart direction and the old nominal clearance geometry."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_leveling import bottom_z_m, rotvec, tilt_deg


def test_tilt_chart_uses_slot_frame_axes():
    for axis in range(2):
        input_deg = np.zeros(3)
        input_deg[axis] = -0.55
        np.testing.assert_allclose(tilt_deg(rotvec(np.deg2rad(input_deg))),
                                   input_deg[:2], atol=1e-12)


def test_air_guard_uses_lowest_point_of_tray_envelope():
    pose = np.eye(4)
    pose[2, 3] = 0.05
    assert np.isclose(bottom_z_m(pose), 0.05)
    pose[:3, :3] = rotvec(np.deg2rad([0, 20, 0]))
    assert bottom_z_m(pose) < 0.04
