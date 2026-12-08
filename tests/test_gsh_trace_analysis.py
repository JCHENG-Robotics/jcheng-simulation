"""Check the pose decomposition used on the C5 contact traces."""

import math
from pathlib import Path
import sys

import pytest

pytest.importorskip("numpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from analyze_gsh_c5_trace import Sample, _pose_change  # noqa: E402


def test_relative_shift_and_tool_rotation_are_distinct_world_xy_terms():
    identity = (1.0, 0.0, 0.0, 0.0)
    quarter_turn = (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5))
    first = Sample(
        0.0, "seating", False, False, (0.0, 0.0, 0.0), (0.002, 0.0, 0.0),
        (0.002, 0.0, 0.0), identity, identity,
    )
    second = Sample(
        0.001, "seating", False, True, (0.001, 0.0, 0.0), (0.001, 0.003, 0.0),
        (0.003, 0.0, 0.0), identity, quarter_turn,
    )

    change = _pose_change(first, second)
    assert change["rotation_deg"] == pytest.approx(0)
    assert change["ee_rotation_deg"] == pytest.approx(90)
    assert change["ee_translation_xy_mm"] == pytest.approx(1)
    assert change["relative_translation_contribution_xy_mm"] == pytest.approx(1)
    assert change["ee_rotation_contribution_xy_mm"] == pytest.approx(math.sqrt(8))
