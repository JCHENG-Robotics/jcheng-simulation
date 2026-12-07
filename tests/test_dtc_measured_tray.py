"""DTC measured tray: registry, model and contact evidence consistency."""

from __future__ import annotations

import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
REGISTRY = (
    ROOT
    / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/physical_parameters.yaml"
)
TRAY = (
    ROOT
    / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/models/dtc_tray.sdf"
)
EVIDENCE = ROOT / "evidence" / "20261207_dtc" / "tray_contact.json"


def _params() -> dict:
    data = yaml.safe_load(REGISTRY.read_text(encoding="utf-8"))
    return {item["name"]: item for item in data["parameters"]}


def test_measured_values_are_recorded_with_provenance() -> None:
    params = _params()
    assert params["gripper_opening"]["source"] == "MEASURED"
    assert params["gripper_opening"]["value"]["measured_stroke"] == 0.10308
    assert params["tray_dimensions"]["value"] == {
        "length_m": 0.128,
        "width_m": 0.086,
        "height_m": 0.044,
        "wall_thickness_m": 0.0056,
        "inner_face_height_m": 0.017,
    }
    assert params["tray_mass"]["value"]["empty_kg"] == 0.069
    fixture = params["insertion_fixture"]["value"]
    assert fixture["opening_width_m"] == 0.087
    assert fixture["depth_m"] == 0.00489
    assert fixture["clearance_m"] == 0.001
    assert fixture["overall_thickness_m"] == 0.00912
    assert fixture["chamfer"] == "none"
    assert fixture["insertion_axis"] == "vertical drop into the pocket"
    assert fixture["opening_length_m"] == 0.129
    assert fixture["plate_size_source"].startswith("ASSUMED")
    assert 0.086 < fixture["opening_width_m"]
    pose = fixture["pose_relative_to_base"]
    assert pose["distance_m"] == 0.14568
    assert pose["frame"] == "base front-edge centre"
    assert pose["axis"] == "+x forward"
    assert pose["lateral_offset_m"] == 0.0
    assert "central axis" in pose["lateral_alignment"]
    assert pose["base_front_edge_x_m"] == 0.04
    assert pose["slot_x_in_base_link_m"] == 0.18568
    assert params["finger_contact_geometry"]["value"]["thickness_m"] == 0.00268
    assert params["finger_contact_geometry"]["value"]["corner_radius_m"] == 0.0
    assert params["finger_contact_material"]["value"] == "PETG-HF"
    assert params["tray_contact_material"]["value"] == "PETG-HF"
    assert params["tray_mass"]["value"]["empty_kg"] == 0.069
    assert params["tray_mass"]["value"]["loaded_kg"] == "UNKNOWN"


def test_unknowns_are_not_invented() -> None:
    params = _params()
    assert params["finger_friction"]["source"] == "LITERATURE"
    assert params["finger_friction"]["value"]["static_range"] == [0.2, 0.4]
    assert params["tray_friction"]["source"] == "LITERATURE"
    assert params["workcell_frames"]["value"]["fixture_frame"] == "UNKNOWN"
    assert params["robot_base_plate"]["value"] == {"thickness_m": 0.013}
    table = params["table"]["value"]
    assert table["usable_area_m"] == [0.73, 0.5]
    assert table["base_back_edge_flush_with_table_edge"] is True
    assert params["workcell_frames"]["value"]["base_back_offset_from_link_m"] == 0.0585


def test_tray_model_matches_the_measured_geometry() -> None:
    text = TRAY.read_text(encoding="utf-8")
    for size in ("0.128 0.086 0.0056", "0.128 0.0056 0.0384", "0.0056 0.0748 0.0384"):
        assert size in text
    assert "<mass>0.069</mass>" in text


def test_tray_contact_evidence_passed() -> None:
    record = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    assert record["outcome"] == "PASS_TRAY_GEOMETRY_CONTACT"
    assert record["tray_spawned"] is True
    assert record["settled_on_ground"] is True
    assert record["mass_matches_registry"] is True
    assert record["tray_mass_kg"] == 0.069
    assert record["offline_only"] is True
    assert record["hardware_access"] is False


def test_stroke_discrepancy_is_recorded_not_hidden() -> None:
    record = json.loads(EVIDENCE.read_text(encoding="utf-8"))
    assert record["stroke_exceeds_model_m"] == 0.00308


def test_table_and_camera_calibration_are_recorded() -> None:
    params = _params()
    assert params["table"]["value"]["height_m"] == 0.749
    assert params["table"]["value"]["base_mounting"].startswith("perpendicular")
    assert params["camera_top"]["value"]["K"][0] == 366.4823
    assert params["camera_top"]["value"]["reprojection_rms_px"] == 0.1642
    assert params["camera_top"]["value"]["T_cell_cam"][0][3] == 0.609462
    assert params["camera_left_wrist"]["value"]["model"] == "Orbbec Gemini 305"
    assert params["camera_left_wrist"]["value"]["K"][0] == 369.7321
    assert params["depth_scale"]["value"]["multiplier"] == 0.8446



def test_own_real_dataset_does_not_place_into_the_tray() -> None:
    path = ROOT / "evidence" / "20261207_dtc" / "tray_placement_check.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    assert data["offline_only"] is True
    assert data["episodes"] == 51
    assert data["detected"] == 51
    assert data["product_in_tray"] == 0


def test_ums1127_events_have_one_release_per_episode() -> None:
    path = ROOT / "evidence" / "20261207_dtc" / "ums1127_20_events.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    assert len(data["episodes"]) == 20
    assert all(item["release_found"] for item in data["episodes"])
    assert all(item["insertion_candidate_frame"] is not None for item in data["episodes"])


def test_ums1127_release_poses_form_one_cluster() -> None:
    path = ROOT / "evidence" / "20261207_dtc" / "ums1127_20_events.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    cluster = data["release_pose_cluster"]
    assert cluster is not None
    assert cluster["rms_deg_max"] < 10.0
    assert len(cluster["median_release_pose_deg"]) == 6


def test_slot_seating_center_and_offset() -> None:
    center = json.loads(
        (ROOT / "evidence/20261207_dtc/slot_drop_center.json").read_text(encoding="utf-8")
    )
    offset = json.loads(
        (ROOT / "evidence/20261207_dtc/slot_drop_offset2mm.json").read_text(encoding="utf-8")
    )
    assert center["outcome"] == "PASS_CENTERED_SEATED"
    assert abs(center["tray_z_m"] - 0.00423) <= 0.0008
    assert offset["outcome"] == "PASS_OFFSET_BLOCKED"
    assert offset["tray_z_m"] > 0.0055
    assert center["offline_only"] is True and offset["offline_only"] is True


def test_figures_are_present() -> None:
    for name in ("slot_seating.png", "sim_to_real.png", "cell_layout.png"):
        path = ROOT / "docs" / "figures" / name
        assert path.is_file() and path.stat().st_size > 10_000
