"""Integrity checks for the OCU Closure L2 evidence bundle."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import py_compile

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidence" / "20261206_ocu_closure"
WORLD = (
    ROOT
    / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/worlds/piper_x_lab.sdf"
)


def test_evidence_script_compiles() -> None:
    py_compile.compile(str(ROOT / "scripts/l2_gazebo_evidence.py"), doraise=True)


def test_nominal_evidence_matches_the_world_hash() -> None:
    record = json.loads((EVIDENCE / "l2_nominal.json").read_text(encoding="utf-8"))
    actual = "sha256:" + hashlib.sha256(WORLD.read_bytes()).hexdigest()
    assert record["world_sha256"] == actual
    assert record["offline_only"] is True
    assert record["hardware_access"] is False
    assert record["ros_domain"] == 43


def test_nominal_evidence_does_not_claim_contact_dynamics() -> None:
    record = json.loads((EVIDENCE / "l2_nominal.json").read_text(encoding="utf-8"))
    assert record["contact_dynamics_verified"] is False
    assert record["outcome"] == "PASS_L2_SUBTASK"


def test_negative_control_fails_closed() -> None:
    record = json.loads(
        (EVIDENCE / "l2_missing_world.json").read_text(encoding="utf-8")
    )
    assert record["scenario"] == "missing-world"
    assert record["outcome"] == "PASS_FAIL_CLOSED"
