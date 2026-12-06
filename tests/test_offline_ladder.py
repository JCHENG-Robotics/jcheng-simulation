"""Tests for the ROS-free offline execution ladder (L0/L1/L3)."""

from __future__ import annotations

import dataclasses
import json
from pathlib import Path

import pytest

from jcheng_simulation_robots.offline.backends import (
    BackendError,
    HardwareAccessDenied,
    build_backend,
)
from jcheng_simulation_robots.offline.kinematics import (
    KinematicsError,
    forward_kinematics,
    load_chain,
    solve_ik,
)
from jcheng_simulation_robots.offline.perturb import (
    PerturbationConfig,
    PerturbationError,
    perceived_object_center,
    sample,
)
from jcheng_simulation_robots.offline.profile_fixture import load_default_profile
from jcheng_simulation_robots.offline.runner import (
    RECORD_SCHEMA,
    load_replay_samples,
    run_and_record,
)
from jcheng_simulation_robots.offline.scene import (
    SCENE_SCHEMA,
    SceneError,
    default_cell_scene,
    load_scene,
)
from jcheng_simulation_robots.offline.smoke import main as smoke_main
from jcheng_simulation_robots.offline.task import run_cell_task

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "tests" / "fixtures" / "offline" / "replay_armpi.jsonl"


@pytest.fixture(scope="module")
def profile():
    return load_default_profile()


@pytest.fixture(scope="module")
def chain(profile):
    return load_chain(profile.urdf)


def _zero(chain):
    return {name: 0.0 for name in chain.movable_names}


def test_chain_is_parsed_from_the_in_tree_urdf(chain):
    assert chain.movable_names == ("joint1", "joint2", "joint3", "joint4", "joint5")
    assert chain.source.endswith("jcheng_armpi_sim.urdf.xacro")
    assert all(joint.kind == "revolute" for joint in chain.joints if joint.movable)


def test_zero_pose_matches_the_urdf_chain_height(chain):
    x, y, z, *_ = forward_kinematics(chain, _zero(chain))
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert z == pytest.approx(0.466, abs=1e-6)


def test_ik_round_trips_reachable_targets(chain):
    seed = _zero(chain)
    for target in ((0.22, 0.0, 0.28), (0.24, 0.0, 0.30), (0.20, 0.0, 0.25)):
        positions, error = solve_ik(chain, target, seed)
        assert error < 1e-4
        assert forward_kinematics(chain, positions)[:3] == pytest.approx(target, abs=2e-4)


def test_unreachable_target_reports_residual_instead_of_raising(chain):
    positions, error = solve_ik(chain, (0.60, 0.0, 0.30), _zero(chain))
    assert error > 0.05
    assert all(name in positions for name in chain.movable_names)


def test_fk_rejects_positions_outside_the_urdf_limits(chain):
    positions = _zero(chain)
    positions["joint2"] = 99.0
    with pytest.raises(KinematicsError):
        forward_kinematics(chain, positions)


def test_scene_is_valid_and_hashed(chain):
    scene = default_cell_scene()
    assert scene.schema == SCENE_SCHEMA
    assert scene.scene_hash.startswith("sha256:")
    assert set(scene.provenance) >= {"table.size_xyz", "shelf_slot", "camera_position_xyz"}
    assert scene.table.top_z == pytest.approx(0.25)


def test_scene_hash_changes_when_an_assumption_changes():
    scene = default_cell_scene()
    changed = dataclasses.replace(scene, shelf_slot_size_xyz=(0.07, 0.06, 0.06))
    assert changed.scene_hash != scene.scene_hash


def test_scene_rejects_out_of_workspace_object():
    scene = default_cell_scene()
    broken = dataclasses.replace(
        scene,
        object_start=dataclasses.replace(scene.object_start, center_xyz=(0.60, 0.0, 0.27)),
    )
    with pytest.raises(SceneError):
        broken.validate()


def test_scene_round_trip_rejects_unknown_fields(tmp_path):
    scene = default_cell_scene()
    path = tmp_path / "scene.json"
    path.write_text(json.dumps(scene.canonical()), encoding="utf-8")
    assert load_scene(path).scene_hash == scene.scene_hash
    payload = json.loads(path.read_text(encoding="utf-8"))
    payload["invented"] = 1
    broken = tmp_path / "broken.json"
    broken.write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(SceneError):
        load_scene(broken)


def test_perturbation_is_seeded_and_bounded():
    config = PerturbationConfig(seed=3, object_xy_m=0.01)
    first = sample(config)
    assert first == sample(config)
    assert abs(first.object_dx_m) <= 0.01
    assert abs(first.object_dy_m) <= 0.01
    assert config.config_hash == PerturbationConfig(seed=3, object_xy_m=0.01).config_hash
    with pytest.raises(PerturbationError):
        PerturbationConfig(object_xy_m=1.0).validate()


def test_perceived_object_is_none_when_occluded():
    scene = default_cell_scene()
    config = PerturbationConfig(seed=0)
    sampled = sample(config)
    assert perceived_object_center(scene, sampled, occluded=False) is not None
    assert perceived_object_center(scene, sampled, occluded=True) is None


def test_backends_are_deterministic_and_have_distinct_levels(profile, chain):
    targets = {name: 0.0 for name in profile.joint_names}
    targets.update({"joint1": 0.2, "joint2": -0.3})
    mock_a = build_backend("mock", profile, chain, seed=7)
    mock_b = build_backend("mock", profile, chain, seed=7)
    kinematic = build_backend("kinematic", profile, chain, seed=7)
    assert mock_a.info.level == "L0"
    assert kinematic.info.level == "L1"
    assert mock_a.info.hardware_access == "none"
    for _ in range(5):
        a = mock_a.step(targets, 0.02)
        b = mock_b.step(targets, 0.02)
        k = kinematic.step(targets, 0.02)
        assert a.positions == b.positions
        assert a.positions != k.positions
    assert mock_a.t_s == pytest.approx(0.10)


def test_hardware_backend_is_refused(profile, chain):
    with pytest.raises(HardwareAccessDenied):
        build_backend("hardware", profile, chain)
    with pytest.raises(BackendError):
        build_backend("does-not-exist", profile, chain)


def test_replay_backend_advances_and_marks_a_gap(profile, chain):
    samples = load_replay_samples(FIXTURE)
    backend = build_backend(
        "replay",
        profile,
        chain,
        replay_samples=samples,
        replay_joint_names=profile.joint_names,
        replay_source_class="synthetic",
        replay_gap_steps=(3,),
    )
    assert backend.info.level == "L3"
    assert backend.observe().t_s == pytest.approx(float(samples[0].get("t_s", 0.0)))
    assert backend.observe().valid
    for _ in range(3):
        observation = backend.step({name: 0.0 for name in profile.joint_names}, 0.02)
    assert observation.t_s > 0.0
    assert not observation.valid
    assert observation.faults == ("replay_gap",)


def test_replay_source_class_is_explicit(profile, chain):
    samples = load_replay_samples(FIXTURE)
    backend = build_backend(
        "replay",
        profile,
        chain,
        replay_samples=samples,
        replay_joint_names=profile.joint_names,
        replay_source_class="synthetic",
    )
    assert backend.info.description.startswith("synthetic")


def test_nominal_task_succeeds_on_both_offline_backends(profile, chain):
    scene = default_cell_scene()
    config = PerturbationConfig(seed=0)
    for kind in ("kinematic", "mock"):
        result = run_cell_task(build_backend(kind, profile, chain, seed=0), scene, profile, chain, sample(config))
        assert result.success, (kind, result.reason)
        assert result.reason == "inserted"
        assert result.inserted and result.grasped
        assert result.placement_error_m is not None and result.placement_error_m < 0.01
        assert result.max_ik_residual_m < 0.01


def test_occlusion_is_a_stable_failure(profile, chain):
    scene = default_cell_scene()
    config = PerturbationConfig(seed=5, occlusion_probability=0.2)
    for kind in ("kinematic", "mock"):
        result = run_cell_task(build_backend(kind, profile, chain, seed=5), scene, profile, chain, sample(config))
        assert not result.success
        assert result.reason == "target_not_perceived"


def test_grasp_slip_is_a_stable_insertion_failure(profile, chain):
    scene = default_cell_scene()
    config = PerturbationConfig(seed=0, grasp_offset_m=0.03)
    result = run_cell_task(
        build_backend("kinematic", profile, chain, seed=0), scene, profile, chain, sample(config)
    )
    assert not result.success
    assert result.reason == "insertion_missed"
    assert result.grasped and not result.inserted
    assert result.placement_error_m is not None and result.placement_error_m > 0.01


def test_record_has_a_stable_id_and_explicit_limitations(profile, chain):
    scene = default_cell_scene()
    config = PerturbationConfig(seed=2)
    first = run_and_record(
        backend=build_backend("kinematic", profile, chain, seed=2),
        scene=scene,
        profile=profile,
        chain=chain,
        config=config,
        seed=2,
    )
    second = run_and_record(
        backend=build_backend("kinematic", profile, chain, seed=2),
        scene=scene,
        profile=profile,
        chain=chain,
        config=config,
        seed=2,
    )
    assert first["schema"] == RECORD_SCHEMA
    assert first["run_id"] == second["run_id"]
    assert first["hardware_access"] == "none"
    assert first["truth_source"] == "simulated"
    assert "L1 only" in first["limitations"]
    assert first["scene"]["hash"] == scene.scene_hash


def test_smoke_cli_succeeds_and_fails_with_stable_exit_codes(tmp_path):
    out = tmp_path / "record.json"
    assert smoke_main(["--backend", "kinematic", "--seed", "0", "--out", str(out)]) == 0
    assert json.loads(out.read_text(encoding="utf-8"))["result"]["success"]
    failure = tmp_path / "failure.json"
    assert smoke_main(["--backend", "kinematic", "--seed", "5", "--occlusion", "0.2", "--out", str(failure)]) == 1
    assert json.loads(failure.read_text(encoding="utf-8"))["result"]["reason"] == "target_not_perceived"


def test_offline_package_does_not_import_ros_or_open_devices():
    package = ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots" / "jcheng_simulation_robots" / "offline"
    text = "\n".join(path.read_text(encoding="utf-8") for path in package.glob("*.py"))
    for token in ("import rclpy", "import serial", "/dev/", "socket", "can.", "pyserial"):
        assert token not in text, token


def test_ocu_world_is_inline_and_has_the_cell_props():
    import xml.etree.ElementTree as ET

    world = ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots" / "robots" / "armpi_ultra" / "worlds" / "ocu_lab_cell.sdf"
    text = world.read_text(encoding="utf-8")
    assert "<mesh" not in text and "https://" not in text
    root = ET.parse(world).getroot()
    models = {element.get("name") for element in root.findall("./world/model")}
    assert {"table", "tray", "shelf", "side_camera", "target_cube"} <= models
    sensors = root.findall(".//sensor")
    assert any(sensor.get("type") == "camera" for sensor in sensors)
