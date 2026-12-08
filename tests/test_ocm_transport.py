"""Contact during a transport hold invalidates the alignment result."""
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_mujoco import NOMINAL, transport_episode


def test_c4_interlock_remains_active_during_budget_hold():
    initial = np.eye(4)
    initial[2, 3] = 0.1
    sample = {"T_B_E": initial.tolist(), "T_B_O_truth": initial.tolist(), "t_s": 0.0,
              "xy_error_mm": 0.1, "grasp_bilateral": True, "tray_contacts": {}}
    calls = []

    def drive(target, grip, steps, phase, *, protect):
        calls.append((phase, protect))
        return "CONTACT_OR_GRASP_LOSS"

    plant = SimpleNamespace(
        scenario=NOMINAL, pick=lambda: sample, transport=lambda: sample,
        trajectory=[sample], kin=SimpleNamespace(fk=lambda q: (np.zeros(3), np.eye(3))),
        data=SimpleNamespace(ctrl=np.zeros(7)), max_slip=0.0, drive=drive,
    )
    result = transport_episode(plant, "B0", None, None)
    assert calls == [("budget_hold", True)]
    assert result["terminal"] == "CONTACT_OR_GRASP_LOSS"
    assert not any(result["c4_levels"].values())
