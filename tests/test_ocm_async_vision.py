"""Check causal delivery and time-coherent acquisition of the fixture datum."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_async_vision import BACKUP, PRIMARY, coherent_controls, latest_capture_ms
from ocm_mujoco import data_quality


def test_capture_uses_latest_delivered_frame_on_its_own_clock():
    capture = latest_capture_ms(431, 40, 13, 20)
    assert capture == 373
    assert capture + 20 <= 431 < capture + 40 + 20


def test_fresh_but_incoherent_peer_can_only_be_ignored_after_latching():
    stamps = {PRIMARY: 1.00, BACKUP: 1.09}
    assert coherent_controls(stamps, 1.095, PRIMARY, True) == ([BACKUP], None)
    assert coherent_controls(stamps, 1.095, PRIMARY, False) == ([], "TIME_COHERENT_DATUM_REQUIRED")


def test_all_three_stamps_have_to_fit_one_window():
    stamps = {PRIMARY: 1.01, BACKUP: 1.09}
    assert coherent_controls(stamps, 1.05, BACKUP, True) == ([BACKUP], None)
    assert coherent_controls(stamps, 1.05, PRIMARY, False) == ([], "TIME_COHERENT_DATUM_REQUIRED")
    assert coherent_controls(stamps, 1.22, PRIMARY, True) == ([], "TIME_COHERENT_CONTROL_UNAVAILABLE")


def test_future_timestamp_is_invalid_even_if_pose_has_low_uncertainty():
    assert data_quality({"valid": True, "age_s": -0.01, "uncertainty_m": 0.0004}) == "INVALID_OBSERVATION_TIMESTAMP"
