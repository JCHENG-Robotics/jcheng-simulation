"""Exercise the static fixture diagnostic without a renderer."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_c5_fixture_depth_check import check_frame, reference_patches
from ocm_rgbd import Intrinsics, MARKERS


def fixture_image():
    camera = Intrinsics(36, 12, 30)
    rgb = np.zeros((12, 36, 3), dtype=np.uint8)
    for index, (color, _) in enumerate(MARKERS["slot"]):
        left = index * 12 + 2
        rgb[2:10, left:left + 8] = 255 * np.asarray(color)
    _, cols = np.indices(rgb.shape[:2])
    depth = 0.5 + cols * 0.0003
    return rgb, depth, camera


def test_rejects_shift_and_bias_but_allows_small_offset():
    rgb, depth, camera = fixture_image()
    patches = reference_patches(rgb, depth, camera)
    assert check_frame(rgb, depth, camera, patches)["outcome"] == "PASS"
    assert check_frame(rgb, depth + 0.0001, camera, patches)["outcome"] == "PASS"
    assert check_frame(rgb, depth + 0.001, camera, patches)["outcome"] == "DEPTH_MISMATCH"
    assert check_frame(rgb, np.roll(depth, 1, axis=1), camera, patches)["outcome"] == "DEPTH_MISMATCH"


def test_low_finite_depth_support_fails_even_with_a_perfect_match():
    rgb, depth, camera = fixture_image()
    patches = reference_patches(rgb, depth, camera)
    _, rows, cols, _ = patches[0]
    partial = depth.copy()
    partial[rows[:16], cols[:16]] = np.nan
    result = check_frame(rgb, partial, camera, patches)
    assert result["markers"][0]["support_pixels"] == 20
    assert result["outcome"] == "FIXTURE_SUPPORT_MISSING"
