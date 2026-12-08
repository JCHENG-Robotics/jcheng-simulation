"""Exercise common-mode fault detection before latching the fixture datum."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_fixture_reference import WitnessHandover, shifted_extrinsic
from ocm_leveling import rotvec
from ocm_view_handover import BACKUP, PRIMARY, FixtureHandover


def views(transform):
    return {name: (transform.copy(), transform.copy()) for name in (PRIMARY, BACKUP)}


def test_independent_witness_unmasks_pair_common_translation_bias():
    clean = np.eye(4)
    biased = views(shifted_extrinsic(clean, 0.003))
    assert FixtureHandover().select(biased)[0] == PRIMARY
    guarded = WitnessHandover()
    guarded.reference = clean
    assert guarded.select(biased)[1] == "INDEPENDENT_FIXTURE_REFERENCE_MISMATCH"
    assert guarded.anchor is None


def test_witness_loss_never_allows_the_original_pair_to_keep_authority():
    guard = WitnessHandover()
    guard.reference = np.eye(4)
    assert guard.select(views(np.eye(4)))[0] == PRIMARY
    guard.reference = None
    assert guard.select(views(np.eye(4)))[1] == "INDEPENDENT_FIXTURE_REFERENCE_UNAVAILABLE"


def test_witness_qualification_checks_orientation_as_well_as_translation():
    guard = WitnessHandover()
    guard.reference = np.eye(4)
    tilted = np.eye(4)
    tilted[:3, :3] = rotvec(np.deg2rad([0, 0, 0.4]))
    assert guard.select(views(tilted))[1] == "INDEPENDENT_FIXTURE_REFERENCE_MISMATCH"
