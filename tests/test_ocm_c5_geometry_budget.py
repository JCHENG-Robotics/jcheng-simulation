"""Check collision-box geometry and the diagnostic symmetric opening calculation."""

from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from dtc_crm_mujoco_c4c5 import PLATE_BLOCK
from ocm_c5_geometry_budget import CORNERS, directional_clearance, pocket_geometry, profile_budget


def modeled_plate_boxes():
    body = ET.fromstring(PLATE_BLOCK.format(x=0))
    return {node.attrib["name"]: (np.fromstring(node.attrib["pos"], sep=" "),
                                  np.fromstring(node.attrib["size"], sep=" "))
            for node in body.findall("geom")}


def test_compiled_box_formula_distinguishes_opening_from_depth():
    lower, upper, floor, rim = pocket_geometry(modeled_plate_boxes())
    np.testing.assert_allclose(1000 * (upper - lower), [129, 87])
    assert 1000 * (rim - floor) == pytest.approx(4.89)


def test_gap_requires_continuous_rims():
    plate = modeled_plate_boxes()
    position, half_size = plate["plate_rim_px"]
    half_size[1] = 0.02
    with pytest.raises(ValueError, match="rectangular pocket floor"):
        pocket_geometry(plate)


def test_asymmetric_wall_gap_and_symmetric_opening_requirement():
    vertices = CORNERS * [0.064, 0.043, 0.022] + [0, 0, 0.022]
    lower, upper, _, _ = pocket_geometry(modeled_plate_boxes())
    pose = np.eye(4)
    pose[0, 3] = 0.0002
    gaps = 1000 * directional_clearance(vertices, pose, lower, upper)
    np.testing.assert_allclose(gaps, [[0.7, 0.5], [0.3, 0.5]], atol=1e-12)
    profile = profile_budget(vertices, pose, lower, upper, 0.00073, 0, 0)
    np.testing.assert_allclose(profile["axis_gap_after_original_reserve_mm"], [-0.43, -0.23])
    np.testing.assert_allclose(profile["symmetric_extra_total_opening_to_zero_margin_mm"], [0.86, 0.46])
