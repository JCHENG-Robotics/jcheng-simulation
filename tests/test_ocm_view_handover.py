"""Cover datum acquisition, cross-view conflict and invalid singleton poses."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_leveling import rotvec
from ocm_view_handover import BACKUP, PRIMARY, FixtureHandover


def poses(translation_mm=0.0, yaw_deg=0.0):
    tray = np.eye(4)
    fixture = np.eye(4)
    tray[0, 3] = fixture[0, 3] = translation_mm / 1000
    fixture[:3, :3] = rotvec(np.deg2rad([0, 0, yaw_deg]))
    return tray, fixture


def test_single_view_cannot_latch_its_own_fixture_datum():
    guard = FixtureHandover()
    assert guard.select({BACKUP: poses()})[1] == "FIXTURE_DATUM_UNAVAILABLE"
    assert guard.anchor is None


def test_backup_can_hold_authority_after_primary_recovers():
    guard = FixtureHandover()
    healthy = {PRIMARY: poses(), BACKUP: poses(0.1)}
    assert guard.select(healthy)[0] == PRIMARY
    assert guard.select({BACKUP: healthy[BACKUP]})[0] == BACKUP
    assert guard.select(healthy)[0] == BACKUP


def test_datum_never_tracks_single_view_translation_or_heading_drift():
    guard = FixtureHandover()
    guard.select({PRIMARY: poses(), BACKUP: poses()})
    for value in (0.2, 0.4, 0.6, 0.8):
        assert guard.select({BACKUP: poses(value)})[0] == BACKUP
    assert guard.select({BACKUP: poses(1.1)})[1] == "FIXTURE_DATUM_MISMATCH"
    assert guard.select({BACKUP: poses(yaw_deg=0.3)})[1] == "FIXTURE_DATUM_MISMATCH"
    np.testing.assert_array_equal(guard.anchor, np.eye(4))


def test_disagreement_is_never_downgraded_to_a_camera_loss():
    guard = FixtureHandover()
    assert guard.select({PRIMARY: poses(), BACKUP: poses(3.0)})[1] == "VIEW_DISAGREEMENT"
    assert guard.anchor is None
