"""Offline checks for pipelines/dual_nero_mujoco. MuJoCo is not required."""

import json
import runpy
import sys
import types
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


def test_overhead_cameras_are_not_counted_as_arms(monkeypatch):
    pytest.importorskip("numpy")
    # The classifier is pure string logic; a stub keeps MuJoCo optional.
    monkeypatch.setitem(sys.modules, "mujoco", types.ModuleType("mujoco"))
    classify = runpy.run_path(str(PIPELINE / "scripts" / "sim_collision_scan.py"))["classify_contact"]
    for camera in ("arm1_top_cam_body", "arm2_top_cam_body"):
        assert classify("arm1_finger1_geom", camera) == "arm_top_cam"
        assert classify(camera, "arm2_link4_capsule_0") == "arm_top_cam"
    assert classify("arm1_finger1_geom", "arm1_link2_capsule_0") == "self_collision"
    assert classify("arm1_finger1_geom", "arm2_finger1_geom") == "arm_arm"


def test_bridge_beams_follow_the_layout_file():
    pytest.importorskip("numpy")
    yaml = pytest.importorskip("yaml")
    build = runpy.run_path(str(PIPELINE / "scripts" / "generate_mjcf.py"))["build_gantry_xml"]
    cfg = yaml.safe_load((PIPELINE / "config" / "mount_layout.yaml").read_text(encoding="utf-8"))

    def beams():
        root = ET.fromstring(f"<g>{build(cfg, 'bridge')}</g>")
        return {g.get("name"): (g.get("pos"), g.get("size")) for g in root.iter("geom")}

    scene = ET.parse(PIPELINE / "sim" / "mjcf" / "dual_nero_bridge.xml").getroot()
    recorded = {g.get("name"): (g.get("pos"), g.get("size")) for g in scene.iter("geom")}
    for name in ("gantry_main_beam", "gantry_cantilever"):
        assert beams()[name] == recorded[name]

    cfg["gantry"]["bridge"].update(center_beam_y_m=0.65, cantilever_arm_length_m=0.4)
    assert beams()["gantry_main_beam"][0].split()[1] == "0.650"
    assert beams()["gantry_cantilever"][0].split()[1] == "0.650"
    assert beams()["gantry_cantilever"][1].split()[1] == "0.420"
