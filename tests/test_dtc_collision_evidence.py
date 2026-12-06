"""DTC collision-closure evidence and process-ownership checks."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
import py_compile

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidence" / "20261206_dtc" / "dtc_collision.json"
WORLD = (
    ROOT
    / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/worlds/piper_x_lab.sdf"
)


def test_collision_evidence_script_compiles() -> None:
    py_compile.compile(str(ROOT / "scripts/dtc_collision_evidence.py"), doraise=True)
    py_compile.compile(str(ROOT / "scripts/process_owner.py"), doraise=True)


def test_collision_closure_passed_on_this_world() -> None:
    record = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    assert record["outcome"] == "PASS_COLLISION_CLOSURE"
    assert record["physics_engine"] == "bullet-featherstone"
    assert record["mesh_collision_failures"] == 0
    assert record["mesh_collision_supported"] is True
    assert record["controllers_ready"] is True
    assert record["gravity_contact_ok"] is True
    assert record["probe_rest_z_m"] == 0.025
    assert record["offline_only"] is True
    assert record["hardware_access"] is False
    assert record["ros_domain"] == 43


def test_collision_evidence_does_not_claim_a_task() -> None:
    record = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    assert "not a grasp" in record["note"]


def test_process_owner_refuses_short_tokens() -> None:
    import sys

    sys.path.insert(0, str(ROOT / "scripts"))
    from process_owner import find_owned

    try:
        find_owned("short")
    except ValueError:
        return
    raise AssertionError("short ownership token must be rejected")


def test_process_owner_token_does_not_match_the_test_process() -> None:
    import sys

    sys.path.insert(0, str(ROOT / "scripts"))
    from process_owner import find_owned

    # A random token cannot own this process group, and the tool never returns
    # its own group.
    assert find_owned("dtc-token-that-matches-nothing-9f3a") == []
