"""Fail-closed regressions for the Gazebo runtime evidence reader."""

from __future__ import annotations

import importlib
from pathlib import Path

import numpy as np
import pytest


@pytest.fixture
def runtime(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "scripts"))
    return importlib.import_module("kic_gazebo_runtime_states")


def test_incomplete_joint_readback_is_rejected(runtime, tmp_path):
    readout = tmp_path / "physics.txt"
    lines = [f"0 joint {joint} 0.1" for joint in runtime.JOINTS if joint != "joint6"]
    lines.extend(f"0 link {link} 0 0 0 0 0 0 1" for link in runtime.MEASURED_LINKS)
    readout.write_text("\n".join(lines), encoding="utf-8")
    with pytest.raises(ValueError, match="missing joint readouts: joint6"):
        runtime._read_probe(readout, 1)


def test_duplicate_link_readback_is_rejected(runtime, tmp_path):
    readout = tmp_path / "physics.txt"
    readout.write_text("0 link link6 0 0 0 0 0 0 1\n0 link link6 0 0 0 0 0 0 1\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate entity readout"):
        runtime._read_probe(readout, 1)


def test_fk_agreement_cannot_hide_a_failed_joint_reset(runtime):
    requested = dict.fromkeys(runtime.JOINTS, 0.2)
    measured = {**requested, "joint6": 0.0}
    poses = {link: np.eye(4) for link in runtime.MEASURED_LINKS}

    class TestChain:
        def resolve_configuration(self, values):
            return values

        def forward(self, values):
            return poses

    sample = {"joint": measured, "link": poses}
    result = runtime._compare({"nonzero": requested}, [sample], TestChain())
    assert result["translation_error"]["max_m"] == 0.0
    assert result["verdict"] == "FAIL"
    assert result["failures"][0]["reason"] == "joint readback outside tolerance"


def test_model_resource_is_resolved_locally(runtime, tmp_path):
    resources = tmp_path / "share"
    mesh = resources / "example" / "mesh.stl"
    mesh.parent.mkdir(parents=True)
    mesh.write_text("local fixture", encoding="utf-8")
    model = (
        '<sdf version="1.11"><model name="piper_x"><link name="base_link">'
        '<visual name="v"><geometry><mesh><uri>{}</uri></mesh></geometry></visual>'
        '</link></model></sdf>'
    )
    world = tmp_path / "world.sdf"
    runtime._write_world(model.format("model://example/mesh.stl").encode(), tmp_path, resources, world)
    assert mesh.as_uri() in world.read_text(encoding="utf-8")
    with pytest.raises(ValueError, match="local"):
        runtime._write_world(model.format("https://example.test/mesh.stl").encode(), tmp_path, resources, world)


@pytest.mark.parametrize(("leader", "fingers", "status"), [
    (0.049999, (0.0249995, -0.0249995), "PASS"),
    (0.05, (0.0, 0.0), "FAIL"),
    (0.0, (0.0, 0.0), "BLOCKED"),
])
def test_native_mimic_requires_leader_travel_and_follower_agreement(runtime, leader, fingers, status):
    class TestChain:
        def resolve_configuration(self, values):
            position = values["gripper"]
            return {"gripper_joint1": position / 2, "gripper_joint2": -position / 2}

    case = {
        "readback": {"gripper": leader, **dict(zip(runtime.GRIPPER_FOLLOWERS, fingers))},
        "commanded": {"gripper": 0.05, "gripper_joint1": 0.025, "gripper_joint2": -0.025},
        "max_arm_joint_error_rad": 0.0,
    }
    result = runtime._mimic_result({"cases": {"open": case}, "verdict": "PASS"}, TestChain())
    assert result["native_mimic"] == status
    assert result["verdict"] == status
    assert case["commanded"] == {"gripper": 0.05}
    assert case["expected_follower_positions_m"] == {
        "gripper_joint1": leader / 2, "gripper_joint2": -leader / 2,
    }


def test_native_probe_rejects_sdf_without_follower_constraints(runtime, tmp_path):
    world = tmp_path / "world.sdf"
    sdf = b'<sdf version="1.11"><model name="piper_x"><link name="base_link"/></model></sdf>'

    class TestChain:
        joints = dict.fromkeys(runtime.GRIPPER_FOLLOWERS)

    with pytest.raises(ValueError, match="SDF mimic for gripper_joint1"):
        runtime._write_world(sdf, tmp_path, tmp_path, world, mimic_chain=TestChain())
    assert not world.exists()
