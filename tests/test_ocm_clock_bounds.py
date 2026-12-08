"""Test the trusted-timestamp bounds used by the simulated queue experiment."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ocm_clock_bounds import BACKUP, PRIMARY, ClockBounds, TimeInterval, causal_interval, coherent_intervals


def test_asymmetric_exchange_contains_a_drifting_capture():
    clock = ClockBounds()
    sensor = lambda t: t + 0.085 + t * 140e-6
    assert clock.sync(10.00, 10.010, sensor(10.002)) is None
    assert clock.sync(10.55, 10.560, sensor(10.552)) is None
    interval, issue = clock.capture_interval(sensor(10.535), 10.56, 10.57)
    assert issue is None
    assert interval.earliest <= 10.535 <= interval.latest


def test_disjoint_clock_exchange_latches_failure():
    clock = ClockBounds()
    assert clock.sync(1.00, 1.008, 1.087) is None
    assert clock.sync(1.55, 1.558, 1.737) == "CLOCK_OFFSET_DISCONTINUITY"
    assert clock.sync(2.1, 2.108, 2.187) == "CLOCK_OFFSET_DISCONTINUITY"
    assert clock.capture_interval(2.124, 2.108, 2.11)[1] == "CLOCK_OFFSET_DISCONTINUITY"


def test_clock_sync_expires_and_wide_exchange_does_not_refresh_it():
    clock = ClockBounds()
    assert clock.sync(1.00, 1.010, 1.087) is None
    assert clock.sync(1.50, 1.540, 1.612) == "CLOCK_SYNC_RTT_OVER_BUDGET"
    assert clock.capture_interval(1.89, 1.82, 1.83)[1] == "CLOCK_SYNC_EXPIRED"


def test_freshness_uses_the_earliest_possible_capture():
    assert causal_interval(1.80, 1.90, 2.00, TimeInterval(-0.01, 0.005))[1] == "STALE_OBSERVATION"
    assert causal_interval(1.95, 1.90, 2.00, TimeInterval(0.0, 0.0))[1] == "CAPTURE_OUTSIDE_DELIVERY_BOUND"


def test_pair_coherence_uses_the_entire_uncertainty_interval():
    controls = {PRIMARY: TimeInterval(1.000, 1.008), BACKUP: TimeInterval(1.044, 1.052)}
    witness = TimeInterval(1.025, 1.032)
    assert coherent_intervals(controls, witness, BACKUP, False) == ([], "TIME_COHERENT_DATUM_REQUIRED")
    assert coherent_intervals(controls, witness, BACKUP, True) == ([BACKUP], None)
