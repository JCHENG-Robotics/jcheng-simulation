"""GSH statistics must keep failed grasps in the registered error sample."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

np = pytest.importorskip("numpy")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import gsh_ablation  # noqa: E402


def _row(group: str, x: float, error: float, present: bool) -> dict:
    return {
        "group": group,
        "x_mm": x,
        "y_mm": 0.0,
        "friction": 0.30,
        "transport_error_mm": error,
        "grasp_present": present,
    }


def test_failed_grasps_stay_in_the_error_statistics():
    rows = [
        _row("B0_original", 0.0, 1.0, True),
        _row("B0_original", 1.0, 2.0, True),
        _row("B1_geometry", 0.0, 1.0, True),
        _row("B1_geometry", 1.0, 86.0, False),
    ]
    stats = gsh_ablation.stats_block(rows, "B0_original")
    entry = stats["B1_geometry"]
    # Unconditional: the failed grasp's 86 mm error sets the median.
    assert entry["n_scenarios"] == 2
    assert entry["n_success"] == 1
    assert entry["median_mm"] == pytest.approx(43.5)
    assert entry["success_only"]["median_mm"] == pytest.approx(1.0)
    # The paired comparison also keeps the failed scenario.
    assert entry["paired_vs_baseline"]["n_pairs"] == 2
    assert entry["paired_vs_baseline"]["median_diff_mm"] == pytest.approx(42.0)
