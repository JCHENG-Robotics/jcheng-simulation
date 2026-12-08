"""The explicit C5 case grid must preserve the end-to-end denominator."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from gsh_c5 import _reference_x_shift_mm, _seat_state, _validate_pre_insertion_x_offset, _validated_cases, main  # noqa: E402


@pytest.mark.parametrize(("extra_args", "steps", "x_offset", "fixture_offset", "observation_bias"), [
    ([], 500, 0.0, 0.0, 0.0),
    (["--verify-seat-steps", "1500"], 1500, 0.0, 0.0, 0.0),
    (["--pre-insertion-x-offset-mm", "-0.075"], 500, -0.075, 0.0, 0.0),
    (["--fixture-x-offset-mm", "0.05"], 500, 0.0, 0.05, 0.0),
    (["--pre-insertion-x-offset-mm", "-0.075", "--reference-observation-x-bias-mm", "0.025"],
     500, -0.075, 0.0, 0.025),
])
def test_explicit_grid_freezes_cases_without_a_prior_c4_pass(
    tmp_path, monkeypatch, extra_args, steps, x_offset, fixture_offset, observation_bias,
):
    cases = [
        {"id": "B9-101", "x_mm": -0.35, "y_mm": 0.24, "friction": 0.26},
        {"id": "B9-102", "x_mm": 0.35, "y_mm": -0.28, "friction": 0.34},
    ]
    raw = [{"c5_prerequisites_1_through_4": False, **case} for case in cases]
    grid = tmp_path / "cases.json"
    grid.write_text(json.dumps({"cases": raw}), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [
        "gsh_c5.py", "--case-grid", str(grid), "--out", str(tmp_path),
        "--descent", "xy_pitch_feedback", *extra_args,
    ])

    main()

    protocol = json.loads((tmp_path / "c5-protocol.json").read_text())
    assert protocol["cases"] == cases
    assert protocol["verify_seat_steps"] == steps
    assert protocol["pre_insertion_x_offset_mm"] == x_offset
    assert protocol["fixture_x_offset_mm"] == fixture_offset
    assert protocol["reference_observation_x_bias_mm"] == observation_bias
    assert "case_grid_sha256" in protocol
    assert "holdout_report_sha256" not in protocol


def test_grid_rejects_duplicate_case_ids():
    case = {"id": "B9-101", "x_mm": 0.0, "y_mm": 0.0, "friction": 0.26}
    with pytest.raises(ValueError, match="case ids must be unique"):
        _validated_cases([case, case])


def test_run_cannot_override_frozen_verification_duration(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", [
        "gsh_c5.py", "--protocol-sha256", "digest", "--out", str(tmp_path),
        "--verify-seat-steps", "1500",
    ])
    with pytest.raises(SystemExit, match="2"):
        main()
    assert "can only be set when freezing" in capsys.readouterr().err


@pytest.mark.parametrize("value", [-0.101, 0.101, float("nan")])
def test_pre_insertion_x_offset_stays_within_the_frozen_range(value):
    with pytest.raises(ValueError, match="must be within"):
        _validate_pre_insertion_x_offset(value, "xy_pitch_feedback")


def test_seat_error_uses_the_translated_pocket_center():
    logger = SimpleNamespace(
        f=SimpleNamespace(tray=0),
        floor=0,
        d=SimpleNamespace(
            xpos=np.array([[0.18610, 0.0, 0.00423]]),
            geom_xpos=np.array([[0.18573, 0.0, 0.002115]]),
        ),
        active_contacts=lambda: {"floor": True, "rim": False},
    )
    seat = _seat_state(logger)
    assert seat["lateral_error_mm"] == pytest.approx(0.37)
    assert seat["floor_supported_and_aligned"]


def test_observation_bias_respects_the_combined_reference_bound():
    assert _reference_x_shift_mm(-0.075, -0.025, "xy_pitch_feedback") == pytest.approx(-0.10)
    with pytest.raises(ValueError, match="combined reference X shift"):
        _reference_x_shift_mm(-0.075, -0.026, "xy_pitch_feedback")


def test_freezes_seat_roll_feedback_window(tmp_path, monkeypatch):
    case = {"id": "B9-301", "x_mm": -0.35, "y_mm": -0.04, "friction": 0.28}
    grid = tmp_path / "cases.json"
    grid.write_text(json.dumps({"cases": [case]}), encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [
        "gsh_c5.py", "--case-grid", str(grid), "--out", str(tmp_path),
        "--descent", "xy_pitch_feedback", "--seat-roll-feedback",
    ])
    main()
    roll = json.loads((tmp_path / "c5-protocol.json").read_text())["seat_roll_feedback"]
    assert roll["active_phases"] == ["seating", "verify_seat"]
    assert roll["correction_limit_rad"] == pytest.approx(0.005235987755982988)


def test_roll_feedback_requires_xy_pitch_descent(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(sys, "argv", [
        "gsh_c5.py", "--case-grid", "unused.json", "--out", str(tmp_path), "--seat-roll-feedback",
    ])
    with pytest.raises(SystemExit, match="2"):
        main()
    assert "requires xy_pitch_feedback" in capsys.readouterr().err
