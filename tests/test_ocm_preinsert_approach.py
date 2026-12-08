"""Check the added no-contact descent limits and per-step stop path."""

from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_mujoco import Plant
from ocm_preinsert_approach import approach_quality, descent_step_m


@pytest.mark.parametrize(("gap", "station", "expected"), [
    (0.080, 0.060, 0.0025),
    (0.062, 0.060, 0.0012),
    (0.0605, 0.060, 0.0),
    (0.021, 0.010, 0.0002),
])
def test_descent_request_preserves_observed_reserve(gap, station, expected):
    assert descent_step_m(gap, 0.0008, station) == pytest.approx(expected)


def test_occlusion_cannot_supply_a_descent_request():
    record = {
        "truth": {"grasp_bilateral": True, "tray_contacts": {}},
        "observation": {"valid": False, "reason": "MARKERS_UNAVAILABLE"},
    }
    assert approach_quality(record, 0.00912) == "MARKERS_UNAVAILABLE"


def test_simulation_guard_breaks_before_next_servo_step():
    plant = Plant.__new__(Plant)
    plant.model = None
    plant.data = SimpleNamespace(ctrl=np.zeros(7), qpos=np.ones(7) * 0.25)
    samples, steps = [], []
    plant.sample = samples.append
    plant.contacts = lambda: {}
    plant.bilateral = lambda _: True
    plant.mj = SimpleNamespace(mj_step=lambda _, data: steps.append(data.ctrl.copy()))

    def guard():
        return "SIM_AIR_FLOOR" if len(steps) == 3 else None

    assert plant.drive(np.ones(6), 0.1, 20, "approach", protect=True, guard=guard) == "SIM_AIR_FLOOR"
    assert len(steps) == 3
    assert samples[-1] == "approach"
    np.testing.assert_array_equal(plant.data.ctrl[:6], plant.data.qpos[:6])
