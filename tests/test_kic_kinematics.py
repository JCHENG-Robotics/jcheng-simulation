"""Independent reference FK for KIC: parser, tree, gripper and determinism."""

from __future__ import annotations

import math
import os
from pathlib import Path

import numpy as np
import pytest

from jcheng_simulation_robots.kic_kinematics import (
    KicChain,
    deterministic_configurations,
    orientation_error,
    rpy_matrix,
    translation_error,
)


def _write(path: Path, text: str) -> Path:
    path.write_text(text, encoding="utf-8")
    return path


def test_rpy_is_fixed_axis_roll_pitch_yaw():
    assert rpy_matrix(0.0, 0.0, math.pi / 2) @ np.array([1.0, 0.0, 0.0]) == pytest.approx(
        [0.0, 1.0, 0.0]
    )
    assert rpy_matrix(math.pi / 2, 0.0, 0.0) @ np.array([0.0, 0.0, 1.0]) == pytest.approx(
        [0.0, -1.0, 0.0]
    )


def test_single_revolute_and_prismatic_chain(tmp_path):
    urdf = _write(
        tmp_path / "chain.urdf",
        """<robot name="test">
  <link name="base"/>
  <link name="arm"/>
  <link name="tool"/>
  <joint name="j1" type="revolute">
    <parent link="base"/><child link="arm"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
  <joint name="slide" type="prismatic">
    <parent link="arm"/><child link="tool"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="0.1" effort="1" velocity="1"/>
  </joint>
</robot>""",
    )
    chain = KicChain.from_urdf(urdf)
    poses = chain.forward({"j1": math.pi / 2, "slide": 0.05})
    assert poses["arm"][:3, 3] == pytest.approx([0.0, 0.0, 0.1])
    # The arm frame has yawed +90 deg, so its local +x translation becomes +y.
    assert poses["tool"][:3, 3] == pytest.approx([0.0, 0.25, 0.1])
    assert poses["tool"][:3, :3] == pytest.approx(rpy_matrix(0, 0, math.pi / 2))


def test_mimic_joint_uses_parent_value(tmp_path):
    urdf = _write(
        tmp_path / "mimic.urdf",
        """<robot name="mimic">
  <link name="base"/><link name="left"/><link name="right"/>
  <joint name="gripper" type="prismatic">
    <parent link="base"/><child link="left"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="0.1" effort="1" velocity="1"/>
  </joint>
  <joint name="finger" type="prismatic">
    <parent link="base"/><child link="right"/>
    <axis xyz="0 0 -1"/><limit lower="-0.05" upper="0" effort="1" velocity="1"/>
    <mimic joint="gripper" multiplier="-0.5" offset="0"/>
  </joint>
</robot>""",
    )
    chain = KicChain.from_urdf(urdf)
    poses = chain.forward({"gripper": 0.08})
    assert poses["left"][2, 3] == pytest.approx(0.08)
    assert poses["right"][2, 3] == pytest.approx(0.04)


def test_reverse_order_mimic_chain_resolves(tmp_path):
    # f3 -> f2 -> f1 -> gripper, declared with the dependants first: resolving
    # the chain takes one pass per link even though `pending` shrinks each pass.
    urdf = _write(
        tmp_path / "mimic_chain.urdf",
        """<robot name="mimic_chain">
  <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/>
  <joint name="f3" type="prismatic">
    <parent link="l3"/><child link="l4"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/>
    <mimic joint="f2" multiplier="1" offset="0"/>
  </joint>
  <joint name="f2" type="prismatic">
    <parent link="l2"/><child link="l3"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/>
    <mimic joint="f1" multiplier="1" offset="0"/>
  </joint>
  <joint name="f1" type="prismatic">
    <parent link="l1"/><child link="l2"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/>
    <mimic joint="gripper" multiplier="1" offset="0"/>
  </joint>
  <joint name="gripper" type="prismatic">
    <parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="0" upper="1" effort="1" velocity="1"/>
  </joint>
</robot>""",
    )
    chain = KicChain.from_urdf(urdf)
    resolved = chain.resolve_configuration({"gripper": 0.25})
    assert resolved["f1"] == pytest.approx(0.25)
    assert resolved["f2"] == pytest.approx(0.25)
    assert resolved["f3"] == pytest.approx(0.25)


def test_pose_errors_are_zero_for_identity_and_pi_for_flip():
    eye = np.eye(4)
    assert translation_error(eye, eye) == 0.0
    assert orientation_error(eye, eye) == 0.0
    flipped = eye.copy()
    flipped[:3, :3] = rpy_matrix(0.0, 0.0, math.pi)
    assert orientation_error(eye, flipped) == pytest.approx(math.pi)


def _asset_paths() -> tuple[Path, Path] | None:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    arm = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf" / "piper_x_description.urdf"
    gripper = (
        root
        / "piper_x"
        / "agx_arm_urdf-680fa925"
        / "piper_x"
        / "urdf"
        / "piper_x_with_gripper_description.xacro"
    )
    if not arm.is_file() or not gripper.is_file():
        return None
    return arm, gripper


@pytest.mark.skipif(_asset_paths() is None, reason="pinned PiPER X asset bundle not installed")
def test_pinned_piper_x_model_is_parsed_and_gripper_is_monotonic():
    arm, gripper = _asset_paths()  # type: ignore[misc]
    chain = KicChain.from_urdf(arm, gripper)
    assert chain.root == "world"
    names = set(chain.joint_names(movable_only=False))
    assert {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper"} <= names
    assert chain.joints["joint1"].lower == pytest.approx(-2.6179938)
    assert chain.joints["gripper"].axis == (0.0, 0.0, 1.0)  # actual xacro, not joint_map.yaml
    separations = []
    for opening in (0.0, 0.025, 0.05, 0.075, 0.1):
        poses = chain.forward({"gripper": opening})
        observation = chain.gripper_observation(poses)
        separations.append(observation["finger_origin_separation_m"])
    assert separations == pytest.approx([0.0, 0.025, 0.05, 0.075, 0.1], abs=1e-9)
    assert all(b >= a for a, b in zip(separations, separations[1:]))


@pytest.mark.skipif(_asset_paths() is None, reason="pinned PiPER X asset bundle not installed")
def test_deterministic_configurations_stay_inside_declared_limits():
    arm, gripper = _asset_paths()  # type: ignore[misc]
    chain = KicChain.from_urdf(arm, gripper)
    configs = deterministic_configurations(chain)
    assert {"zero", "midpoint", "joint6_zero_branch", "joint6_minus_half_pi_branch"} <= set(configs)
    for name, values in configs.items():
        for joint_name, value in values.items():
            joint = chain.joints[joint_name]
            if joint.lower is not None:
                assert joint.lower - 1e-9 <= value <= joint.upper + 1e-9, (
                    name,
                    joint_name,
                    value,
                )
        chain.forward(values)


@pytest.mark.skipif(_asset_paths() is None, reason="pinned PiPER X asset bundle not installed")
def test_joint_map_gripper_axes_match_the_xacro():
    import yaml

    arm, gripper = _asset_paths()  # type: ignore[misc]
    chain = KicChain.from_urdf(arm, gripper)
    joint_map = yaml.safe_load((Path(__file__).resolve().parents[1] / "docs/robots/piper_x/joint_map.yaml").read_text())
    master = joint_map["end_effector"]["master"]
    assert master["axis"] == list(chain.joints["gripper"].axis)
    for row in joint_map["end_effector"]["mimic"]:
        assert row["axis"] == list(chain.joints[row["name"]].axis)
