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


@pytest.mark.parametrize("part", ("beam", "camera"))
def test_layout_verifier_rejects_low_overhead_parts(part):
    pytest.importorskip("numpy")
    script = runpy.run_path(str(PIPELINE / "scripts" / "verify_layout.py"))
    if part == "beam":
        script["cfg"]["gantry"]["beam_bottom_z_m"] = 0.85
    else:
        script["cfg"]["cameras"]["arm2_top_cam_nominal"]["xyz_m"][2] = 0.9
    with pytest.raises(AssertionError, match=f"(?i){part} clearance"):
        script["main"]()


@pytest.mark.parametrize("arm", ("arm1", "arm2"))
@pytest.mark.parametrize("height, message", ((0.2, "beam clearance"), (0.03, "scene does not match")))
def test_layout_verifier_checks_the_height_of_each_arm(arm, height, message):
    pytest.importorskip("numpy")
    script = runpy.run_path(str(PIPELINE / "scripts" / "verify_layout.py"))
    script["cfg"]["arms"][arm]["base_xyz_m"][2] = height
    with pytest.raises(AssertionError, match=message):
        script["main"]()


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


@pytest.fixture
def gantry():
    """Return the layout and a function that builds its gantry geometry."""
    pytest.importorskip("numpy")
    yaml = pytest.importorskip("yaml")
    build = runpy.run_path(str(PIPELINE / "scripts" / "generate_mjcf.py"))["build_gantry_xml"]
    cfg = yaml.safe_load((PIPELINE / "config" / "mount_layout.yaml").read_text(encoding="utf-8"))
    return cfg, lambda kind: _boxes(ET.fromstring(f"<g>{build(cfg, kind)}</g>"))


def _boxes(root):
    return {
        geom.get("name"): tuple([float(v) for v in geom.get(key).split()] for key in ("pos", "size"))
        for geom in root.iter("geom")
        if "gantry" in geom.get("name") or "top_cam" in geom.get("name")
    }


@pytest.mark.parametrize("kind, name", zip(("box_frame", "bridge"), SCENES))
def test_recorded_gantry_matches_the_layout_file(gantry, kind, name):
    _, boxes = gantry
    assert boxes(kind) == _boxes(ET.parse(PIPELINE / "sim" / "mjcf" / name).getroot())


def test_bridge_beams_follow_the_layout_file(gantry):
    cfg, boxes = gantry
    cfg["gantry"]["bridge"].update(
        posts_xy_m=[[-0.08, 0.65], [1.18, 0.65]], center_beam_y_m=0.65, cantilever_arm_length_m=0.4
    )
    built = boxes("bridge")
    assert built["gantry_main_beam"] == ([0.55, 0.65, 1.12], [0.61, 0.02, 0.02])
    assert built["gantry_cantilever"] == ([0.55, 0.65, 1.12], [0.02, 0.42, 0.02])


def test_box_frame_beams_follow_the_posts(gantry):
    cfg, boxes = gantry
    cfg["gantry"]["box_frame"]["posts_xy_m"] = [[-0.08, -0.18], [1.28, -0.18], [-0.08, 1.38], [1.28, 1.38]]
    built = boxes("box_frame")
    assert built["gantry_beam_y0"] == ([0.6, -0.18, 1.12], [0.66, 0.02, 0.02])
    assert built["gantry_beam_x1"] == ([1.28, 0.6, 1.12], [0.02, 0.76, 0.02])
    assert built["gantry_cam_beam_0"] == ([0.6, 0.3, 1.12], [0.66, 0.02, 0.02])


def test_camera_collision_body_follows_the_configured_height(gantry):
    cfg, boxes = gantry
    cfg["cameras"]["arm1_top_cam_nominal"]["xyz_m"][2] = 0.8
    for kind in ("box_frame", "bridge"):
        assert boxes(kind)["arm1_top_cam_body"][0][2] == 0.8
        assert boxes(kind)["arm2_top_cam_body"][0][2] == 1.07
