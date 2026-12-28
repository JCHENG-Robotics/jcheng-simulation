"""Offline checks for pipelines/dual_nero_mujoco. MuJoCo is not required."""

import json
import runpy
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PIPELINE = Path(__file__).resolve().parents[1] / "pipelines" / "dual_nero_mujoco"
SCENES = ("dual_nero_scene.xml", "dual_nero_bridge.xml")


def test_layout_verifier_passes(capsys):
    pytest.importorskip("numpy")
    runpy.run_path(str(PIPELINE / "scripts" / "verify_layout.py"), run_name="__main__")
    assert "ALL CHECKS PASSED" in capsys.readouterr().out


@pytest.mark.parametrize("name", SCENES)
def test_scenes_are_mesh_free_with_two_seven_joint_arms(name):
    root = ET.parse(PIPELINE / "sim" / "mjcf" / name).getroot()
    assert not list(root.iter("mesh"))
    joints = {joint.get("name") for joint in root.iter("joint")}
    for arm in ("arm1", "arm2"):
        assert {f"{arm}_joint{i}" for i in range(1, 8)} <= joints


def test_readme_quotes_the_recorded_collision_rates():
    report = json.loads((PIPELINE / "docs" / "sim_collision_report.json").read_text(encoding="utf-8"))
    readme = (PIPELINE / "README.md").read_text(encoding="utf-8")
    rates = {
        scene: data["collision_scan"]["collision_sample_rates_pct"]
        for scene, data in report["scenes"].items()
    }
    for label, key in (
        ("Arm and gantry", "arm_gantry"),
        ("Arm and table", "arm_table"),
        ("Arm and arm", "arm_arm"),
        ("Self collision, including the arm's own riser", "self_collision"),
    ):
        box, bridge = (rates[scene].get(key, 0.0) for scene in ("box_frame", "bridge"))
        assert f"| {label} | {box:.2f}% | {bridge:.2f}% |" in readme
