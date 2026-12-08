#!/usr/bin/env python3
"""Read collision geometry and replay C5 aperture margins without actuating the plant."""

from __future__ import annotations

import argparse
from itertools import product
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_async_vision_analysis import read_runs
from ocm_clock_bounds import CASES


PROFILE_DELTAS_MM = {
    "modeled": (0.0, 0.0),
    "slot_narrower_tray_wider": (-0.2, 0.2),
    "slot_wider": (1.0, 0.0),
}
ANGULAR_SENSITIVITY_DEG = 0.10
CORNERS = np.asarray(tuple(product((-1.0, 1.0), repeat=3)))


def collision_boxes(plant, name):
    model = plant.model
    boxes = {}
    for index in range(model.ngeom):
        if model.geom_bodyid[index] != plant.ids[name] or not model.geom_contype[index]:
            continue
        if model.geom_type[index] != plant.mj.mjtGeom.mjGEOM_BOX or not np.allclose(
            model.geom_quat[index], [1, 0, 0, 0], atol=1e-12, rtol=0
        ):
            raise ValueError(f"{name} no longer uses axis-aligned collision boxes")
        boxes[model.geom(index).name] = (model.geom_pos[index].copy(), model.geom_size[index].copy())
    return boxes


def pocket_geometry(boxes):
    def surface(name, axis, sign):
        position, size = boxes[name]
        return float(position[axis] + sign * size[axis])

    lower = np.asarray([surface("plate_rim_n" + axis, i, 1) for i, axis in enumerate("xy")])
    upper = np.asarray([surface("plate_rim_p" + axis, i, -1) for i, axis in enumerate("xy")])
    floor = surface("plate_base", 2, 1)
    rims = [(surface(name, 2, -1), surface(name, 2, 1)) for name in boxes if name.startswith("plate_rim_")]
    continuous_walls = all(
        surface(f"plate_rim_{side}{axis}", 1 - index, -1) <= lower[1 - index] + 1e-12
        and surface(f"plate_rim_{side}{axis}", 1 - index, 1) >= upper[1 - index] - 1e-12
        for index, axis in enumerate("xy") for side in "np"
    )
    covered_floor = all(surface("plate_base", i, -1) <= lower[i] and
                        surface("plate_base", i, 1) >= upper[i] for i in range(2))
    if len(boxes) != 5 or len(rims) != 4 or not continuous_walls or not covered_floor or not (
        np.all(lower < upper) and all(
        np.isclose(rim[0], floor, atol=1e-12, rtol=0) for rim in rims
    ) and np.allclose([rim[1] for rim in rims], rims[0][1], atol=1e-12, rtol=0) and rims[0][1] > floor):
        raise ValueError("expected four same-height rim boxes seated on a rectangular pocket floor")
    return lower, upper, floor, rims[0][1]


def directional_clearance(vertices, slot_to_tray, lower, upper):
    projected = vertices @ slot_to_tray[:3, :3].T + slot_to_tray[:3, 3]
    return np.vstack((projected[:, :2].min(axis=0) - lower, upper - projected[:, :2].max(axis=0)))


def profile_budget(vertices, pose, lower, upper, reserve, slot_delta_mm, tray_delta_mm):
    profile = vertices.copy()
    if tray_delta_mm:
        center = (vertices[:, :2].max(axis=0) + vertices[:, :2].min(axis=0)) / 2
        size = np.ptp(vertices[:, :2], axis=0)
        profile[:, :2] = center + (vertices[:, :2] - center) * (1 + tray_delta_mm / (1000 * size))
    opening = slot_delta_mm / 2000
    raw = directional_clearance(profile, pose, lower - opening, upper + opening).min(axis=0)
    remaining = 1000 * (raw - reserve)
    angular = 2 * np.linalg.norm(profile, axis=1).max() * np.sin(np.deg2rad(ANGULAR_SENSITIVITY_DEG) / 2)
    return {
        "nominal_axis_gap_mm": (1000 * raw).tolist(),
        "axis_gap_after_original_reserve_mm": remaining.tolist(),
        "axis_gap_after_added_angle_bound_mm": (remaining - 1000 * angular).tolist(),
        "added_angle_displacement_bound_mm": 1000 * float(angular),
        "symmetric_extra_total_opening_to_zero_margin_mm": (2 * np.maximum(0, -remaining)).tolist(),
    }


def analyze_endpoint(row, vertices, lower, upper):
    result = row["result"]
    final = result["records"][-1]
    obs = final["observation"]
    recorded = result["final_c5_preflight"]
    if recorded["result"] != "BLOCKED" or recorded["insert_commands"] != 0:
        raise ValueError("expected frozen C5-blocked air evidence")
    if result["terminal"] != "STATIONS_COMPLETE":
        return {"c5_reason": recorded["reason"], "trajectory_terminal": result["terminal"]}
    if ocm.data_quality(obs) is not None or obs["tray_view"] != obs["slot_view"]:
        raise ValueError("completed path lacks a valid same-camera endpoint")
    pose, truth = (np.asarray(item) for item in (obs["T_S_O"], final["truth"]["T_S_O_truth"]))
    observed = directional_clearance(vertices, pose, lower, upper)
    actual = directional_clearance(vertices, truth, lower, upper)
    reserve = obs["uncertainty_m"]
    preflight = ocm.insertion_preflight({
        "c4_levels": {"D": result["prior"]["transport"]["c4_levels"]["D"] and result["prior"]["post_level_d"]
                      and final["truth"]["xy_error_mm"] <= ocm.LEVELS_MM["D"]},
        "observations": [obs],
    })
    after_reserve = 1000 * (observed.min(axis=0) - reserve)
    worst_wall_error = float(1000 * np.max(observed - actual))
    nominal_clearance = 1000 * (upper - lower - np.ptp(vertices[:, :2], axis=0)) / 2
    return {
        "trajectory_terminal": result["terminal"], "c5_reason": preflight["reason"],
        "reserve_mm": 1000 * reserve, "recorded_original_gate": recorded["reason"],
        "same_original_margin": bool(np.allclose(preflight["remaining_gap_mm"], after_reserve,
                                                 atol=1e-9, rtol=0)),
        "same_legacy_projection": bool(np.allclose(ocm.insertion_clearance_m(pose), observed.min(axis=0),
                                                   atol=1e-12, rtol=0)),
        "wall_gap_mm": (1000 * observed).tolist(), "true_wall_gap_mm": (1000 * actual).tolist(),
        "max_wall_overstatement_mm": worst_wall_error,
        "level_centered_gap_after_original_reserve_mm": (nominal_clearance - 1000 * reserve).tolist(),
        "minimum_original_budgeted_gap_mm": after_reserve.tolist(),
        "profiles": {name: profile_budget(vertices, pose, lower, upper, reserve, *deltas)
                     for name, deltas in PROFILE_DELTAS_MM.items()},
    }


def run(args, mujoco):
    rows, manifests = read_runs(args.runs, CASES, "ocm-device-clock-bounds")
    summary = {}
    model_geometry = None
    cfg = ocm.base_model_path()
    for case, episodes in rows.items():
        scenario = ocm.Scenario(**next(iter(episodes.values()))["scenario"])
        plant = ocm.Plant(mujoco, cfg, scenario)
        if any(episode["physics_sha256"] != plant.physics_sha or episode["model_sha256"] != plant.model_sha
               for episode in episodes.values()):
            raise ValueError(f"replay geometry differs from recorded scene: {case}")
        tray = collision_boxes(plant, "dtc_tray")
        slot = collision_boxes(plant, "slot_plate")
        if len(tray) != 5:
            raise ValueError("expected tray floor and four collision walls")
        vertices = np.vstack([position + CORNERS * size for position, size in tray.values()])
        lower, upper, floor, rim = pocket_geometry(slot)
        wall_x = 2000 * tray["tray_wall_px"][1][0]
        wall_y = 2000 * tray["tray_wall_py"][1][1]
        geometry = {
            "tray_collision_geoms": sorted(tray), "slot_collision_geoms": sorted(slot),
            "tray_outer_mm": (1000 * np.ptp(vertices, axis=0)).tolist(),
            "tray_model_mass_g": 1000 * float(plant.model.body_mass[plant.ids["dtc_tray"]]),
            "tray_floor_and_xy_wall_thickness_mm": [2000 * tray["tray_floor"][1][2], wall_x, wall_y],
            "slot_opening_mm": (1000 * (upper - lower)).tolist(),
            "slot_center_in_base_m": plant.model.body_pos[plant.ids["slot_plate"]].tolist(),
            "slot_floor_mm": 1000 * floor, "slot_rim_mm": 1000 * rim, "pocket_depth_mm": 1000 * (rim - floor),
            "level_centered_nominal_per_side_mm": (500 * (upper - lower - np.ptp(vertices[:, :2], axis=0))).tolist(),
        }
        if model_geometry is not None and geometry != model_geometry:
            raise ValueError(f"scenario changed cavity geometry: {case}")
        model_geometry = geometry
        summary[case] = {arm: analyze_endpoint(row, vertices, lower, upper) for arm, row in episodes.items()}
    complete = [item for group in summary.values() for item in group.values()
                if item["trajectory_terminal"] == "STATIONS_COMPLETE"]
    checks = {
        "all_completed_endpoints_match_legacy_projection": bool(complete) and all(
            item["same_legacy_projection"] for item in complete
        ),
        "model_centered_level_margin_below_current_reserve": all(
            max(item["level_centered_gap_after_original_reserve_mm"]) < 0 for item in complete
        ),
        "original_c5_gate_reproduces_on_completed_endpoints": all(
            item["same_original_margin"] and item["recorded_original_gate"] == item["c5_reason"]
            == "NO_POSITIVE_ALIGNMENT_MARGIN" for item in complete
        ),
    }
    output = {
        "checks": checks, "compiled_geometry": model_geometry, "scenarios": summary,
        "episode_count": sum(map(len, summary.values())), "completed_air_endpoints": len(complete),
        "replay_input_manifests": manifests,
        "profile_total_delta_mm_slot_then_tray": PROFILE_DELTAS_MM,
        "added_angle_sensitivity_deg": ANGULAR_SENSITIVITY_DEG,
        "actuated": False, "insert_commands": 0, "engine": mujoco.__version__,
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT, text=True).strip(),
        "analysis_source_sha256": ocm.sha(Path(__file__).read_bytes()),
    }
    ocm.as_json(args.out, output)
    if not all(checks.values()):
        raise SystemExit(f"geometry checks failed: {checks}")
    print(f"{len(complete)} air endpoints retain negative budgeted margins; no actuator calls.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
