"""Check that each offline sensor fault has a separate, reproducible input effect."""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_c5_sensor_budget import BACKUP, PRIMARY, PROFILES, perturb, require_station_coverage


def test_scale_and_offset_modify_depth_only():
    rgb = np.full((2, 4, 3), 128, dtype=np.uint8)
    depth = np.full((2, 4), 0.5, dtype=np.float32)
    color, scaled = perturb(rgb, depth, PROFILES["scale_plus_0p2pct"])
    np.testing.assert_array_equal(color, rgb)
    np.testing.assert_allclose(scaled, 0.501)
    color, offset = perturb(rgb, depth, PROFILES["offset_minus_1mm"])
    np.testing.assert_array_equal(color, rgb)
    np.testing.assert_allclose(offset, 0.499)
    np.testing.assert_allclose(depth, 0.5)


def test_registration_shift_does_not_wrap_depth_at_image_edges():
    depth = np.array([[0.3, 0.4, 0.5, 0.6]])
    rgb = np.zeros((1, 4, 3), dtype=np.uint8)
    _, left = perturb(rgb, depth, PROFILES["reg_left_1px"])
    _, right = perturb(rgb, depth, PROFILES["reg_right_1px"])
    np.testing.assert_allclose(left, [[0.4, 0.5, 0.6, np.nan]])
    np.testing.assert_allclose(right, [[np.nan, 0.3, 0.4, 0.5]])


def test_blackout_keeps_depth_but_cannot_leave_color_markers():
    rgb = np.full((2, 3, 3), 250, dtype=np.uint8)
    depth = np.ones((2, 3))
    dark, unchanged = perturb(rgb, depth, PROFILES["blank_rgb"])
    assert not dark.any()
    np.testing.assert_array_equal(unchanged, depth)


@pytest.mark.parametrize("fault", ("missing_camera", "duplicate_camera", "early_stop"))
def test_incomplete_held_out_capture_cannot_pass_replay(fault):
    samples = [{"station_mm": station, "view": view}
               for station in (80.0, 60.0, 40.0, 30.0) for view in (PRIMARY, BACKUP)]
    capture = {"samples": samples, "frozen_route": {"terminal": "STATIONS_COMPLETE"}}
    require_station_coverage(capture, "held_sensor_xy")
    if fault == "missing_camera":
        samples.pop()
    elif fault == "duplicate_camera":
        samples[-1] = samples[-2]
    else:
        capture["frozen_route"]["terminal"] = "TIMEOUT"
    with pytest.raises(ValueError, match="incomplete air station/view coverage: held_sensor_xy"):
        require_station_coverage(capture, "held_sensor_xy")
