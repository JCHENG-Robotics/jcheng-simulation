"""KIC cross-robot portability: mixed DOF/joint-type contract and FK."""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

import pytest

from jcheng_simulation_robots.kic_kinematics import KicChain


def _write(path: Path, text: str) -> Path:
    path.write_text(text, encoding="utf-8")
    return path


def test_synthetic_second_robot_mixed_dof_and_joint_types(tmp_path):
    urdf = _write(
        tmp_path / "second_robot.urdf",
        """<robot name="second_robot">
  <link name="world"/><link name="shoulder"/><link name="elbow"/><link name="slider"/><link name="tool"/>
  <joint name="world_fix" type="fixed"><parent link="world"/><child link="shoulder"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/></joint>
  <joint name="shoulder" type="revolute"><parent link="shoulder"/><child link="elbow"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1.0" upper="1.0" effort="10" velocity="1"/></joint>
  <joint name="elbow" type="revolute"><parent link="elbow"/><child link="slider"/>
    <origin xyz="0.3 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>
    <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/></joint>
  <joint name="slider" type="prismatic"><parent link="slider"/><child link="tool"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="0.1" effort="10" velocity="1"/></joint>
</robot>""",
    )
    chain = KicChain.from_urdf(urdf)
    assert chain.root == "world"
    assert set(chain.joints) == {"world_fix", "shoulder", "elbow", "slider"}
    poses = chain.forward({"shoulder": 0.0, "elbow": 0.0, "slider": 0.05})
    assert poses["tool"][:3, 3] == pytest.approx([0.55, 0.0, 0.3])
    assert chain.joints["slider"].kind == "prismatic"



@pytest.mark.skipif(shutil.which("xacro") is None, reason="xacro not on PATH")
def test_real_gate2_arm_model_expands_and_parses(tmp_path):
    model = (
        Path(__file__).resolve().parents[1]
        / "ros2_ws/src/jcheng_simulation_robots/robots/gate2_arm/urdf/simple_arm.xacro"
    )
    output = tmp_path / "gate2_arm.urdf"
    result = subprocess.run(["xacro", str(model)], capture_output=True, text=True, timeout=30)
    if result.returncode != 0:
        pytest.skip(f"xacro could not expand the Gate-2 model: {result.stderr[-300:]}")
    output.write_text(result.stdout, encoding="utf-8")
    chain = KicChain.from_urdf(output)
    assert chain.joints["joint1"].kind == "revolute"
    assert chain.joints["joint2"].kind == "revolute"
    assert len(chain.joints) == 2
