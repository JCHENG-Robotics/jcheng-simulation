#!/usr/bin/env python3
"""Bounded, offline-only PiPER X OCM experiments over the DTC-CRM plant."""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
from xml.etree import ElementTree as ET

import numpy as np

import dtc_crm_mujoco_c4c5 as crm
from gsh_lab import ArmKinematics, base_model_path, pose, rel_pose, s_curve, se3_log
from ocm_rgbd import Intrinsics, MARKERS, RADIUS_M, estimate


ROOT = Path(__file__).resolve().parents[1]
VERSION = "ocm-g1.2"
ORACLE = "SIMULATION_GROUND_TRUTH"
VISION = "RENDERED_IMAGE_ESTIMATE"
PREDICTION = "KINEMATIC_PREDICTION"
PHYSICS_DT = 0.001
CORRECTION_STEPS = 450
MAX_CORRECTIONS = 4
MAX_STEP_M = 0.002
XY_STOP_M = 0.0004
RESPONSE_MIN = 0.20
MAX_AGE_S = 0.20
INHAND_SLIP_M = 0.001
RENDER_SIZE = (960, 720)
FOVY = 41.0
CONTACT_BODIES = {"gripper_link1", "gripper_link2"}
LEVELS_MM = {"A": 5.0, "B": 2.0, "C": 1.0, "D": 0.4}
CONTROLLERS = ("B0", "B1", "B2", "B3", "B4", "B5")


@dataclass(frozen=True)
class Scenario:
    name: str
    tray_x_mm: float = 0
    tray_y_mm: float = 0
    yaw_deg: float = 0
    friction: float = 0.30
    smooth: bool = False
    vision_fault: str = "none"
    close: float = crm.GRIPPER_CLOSE


NOMINAL = Scenario("nominal")
DEVELOPMENT = (NOMINAL, Scenario("dev_pos_x", tray_x_mm=2), Scenario("dev_smooth", smooth=True))
CONFIRM = (
    Scenario("center_step"), Scenario("center_smooth", smooth=True),
    Scenario("x_neg_step", tray_x_mm=-2), Scenario("x_neg_smooth", tray_x_mm=-2, smooth=True),
    Scenario("x_pos_step", tray_x_mm=2), Scenario("x_pos_smooth", tray_x_mm=2, smooth=True),
    Scenario("y_neg", tray_y_mm=-1.5), Scenario("y_pos", tray_y_mm=1.5),
    Scenario("low_friction", friction=0.20), Scenario("high_friction", friction=0.40),
)
HELD_OUT = (
    Scenario("held_xy_yaw", tray_x_mm=1.5, tray_y_mm=-1.0, yaw_deg=0.8),
    Scenario("held_xy_smooth", tray_x_mm=-2.5, tray_y_mm=1.2, smooth=True),
    Scenario("held_friction_yaw", friction=0.25, yaw_deg=-1.3),
    Scenario("held_yaw_smooth", friction=0.35, yaw_deg=1.5, smooth=True),
)
NEGATIVE = (
    Scenario("occluded", vision_fault="occluded"),
    Scenario("temporary_occlusion", vision_fault="occluded_once"),
    Scenario("stale", vision_fault="stale"),
    Scenario("bad_calibration", vision_fault="bad_calibration"),
    Scenario("depth_bias", vision_fault="depth_bias"),
    Scenario("open_gripper", close=0.10),
)
CAMERAS = {
    "side_oblique": ((0.27, -0.52, 0.43), (0.25, 0, 0.066)),
    "top_oblique": ((0.25, 0.36, 0.52), (0.25, 0, 0.065)),
}


def vector_str(values):
    return " ".join(f"{value:.12g}" for value in values)


def calibration(position, target):
    """Fixed calibration from the scene declaration, CV optical axes x-right/y-down/z-forward."""
    p = np.asarray(position)
    look = np.asarray(target) - p
    look /= np.linalg.norm(look)
    right = np.cross(look, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, look)
    return pose(np.column_stack((right, -up, look)), p), (*right, *up)


CALIBRATION = {name: calibration(*spec) for name, spec in CAMERAS.items()}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def rotation_deg(rotation):
    return float(np.degrees(np.arccos(np.clip((np.trace(rotation) - 1.0) / 2.0, -1, 1))))


def as_json(path, payload):
    path.write_text(json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n")


def scene_text(model_text, scenario, marked=True, *, extra_cameras=None):
    xml = ET.fromstring(crm._build(model_text))
    world = xml.find("worldbody")
    tray = world.find("body[@name='dtc_tray']")
    slot = world.find("body[@name='slot_plate']")
    tray.set("pos", vector_str((crm.PICK_X + scenario.tray_x_mm / 1000, scenario.tray_y_mm / 1000, 0)))
    yaw = math.radians(scenario.yaw_deg) / 2
    tray.set("quat", vector_str((math.cos(yaw), 0, 0, math.sin(yaw))))
    if marked:
        assets = xml.find("asset")
        for body, layout in ((tray, MARKERS["tray"]), (slot, MARKERS["slot"])):
            for index, (color, point) in enumerate(layout):
                name = f"ocm_{body.get('name')}_{index}"
                ET.SubElement(assets, "material", name=name, rgba=vector_str((*color, 1)),
                              emission="1", specular="0", shininess="0")
                ET.SubElement(body, "geom", name=name, type="sphere", size=str(RADIUS_M),
                              pos=vector_str(point), material=name, group="2", mass="0",
                              contype="0", conaffinity="0")
        for name, (position, _) in CAMERAS.items():
            ET.SubElement(world, "camera", name=name, pos=vector_str(position),
                          xyaxes=vector_str(CALIBRATION[name][1]), fovy=str(FOVY))
        for name, (position, target) in (extra_cameras or {}).items():
            if name in CAMERAS:
                raise ValueError(f"duplicate OCM camera: {name}")
            ET.SubElement(world, "camera", name=name, pos=vector_str(position),
                          xyaxes=vector_str(calibration(position, target)[1]), fovy=str(FOVY))
    return ET.tostring(xml, encoding="unicode")


class Plant:
    """Actuate only the seven CRM position servos in a freshly simulated episode."""

    def __init__(self, mujoco, path, scenario, marked=True, *, extra_cameras=None):
        self.mj = mujoco
        self.scenario = scenario
        source = path.read_text()
        xml = scene_text(source, scenario, marked=marked, extra_cameras=extra_cameras)
        meshdir = (path.parent / "../../agx_arm_urdf").resolve()
        # Run-local XML with a canonical fingerprint independent of its host path.
        self.scene_sha = sha(xml.encode())
        self.model_sha = sha(source.encode())
        asset = ET.fromstring(source).find("asset")
        self.mesh_sha = {
            mesh.get("file"): sha((meshdir / mesh.get("file")).read_bytes())
            for mesh in asset.findall("mesh")
        }
        self.physics_sha = sha(json.dumps(
            {"xml": scene_text(source, scenario, marked=False), "mesh": self.mesh_sha,
             "friction_override": scenario.friction}, sort_keys=True).encode())
        with tempfile.TemporaryDirectory(prefix="ocm-model-") as temp:
            xml_path = Path(temp) / "scene.xml"
            xml_path.write_text(xml.replace('meshdir="../../agx_arm_urdf"', f'meshdir="{meshdir}"'))
            self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.ids = {name: self.model.body(name).id for name in
                    ("base_link", "link6", "gripper_link", "dtc_tray", "slot_plate")}
        for geom in range(self.model.ngeom):
            body = self.model.body(self.model.geom_bodyid[geom]).name
            if body == "dtc_tray" or (body in CONTACT_BODIES and self.model.geom_contype[geom] == 1):
                self.model.geom_friction[geom] = [scenario.friction, 0.005, 0.0005]
        # Only the two inherited finger mimic constraints may exist.
        if self.model.neq != 2 or any(
            eq != mujoco.mjtEq.mjEQ_JOINT for eq in self.model.eq_type
        ):
            raise ValueError("unexpected constraint in OCM plant")
        for idx, (joint, coeff) in enumerate((("gripper_joint1", 0.5), ("gripper_joint2", -0.5))):
            if (self.model.joint(self.model.eq_obj1id[idx]).name != joint
                    or self.model.joint(self.model.eq_obj2id[idx]).name != "gripper"
                    or not math.isclose(self.model.eq_data[idx, 1], coeff)):
                raise ValueError("unexpected gripper mimic identity")
        expected = [*(f"joint{idx}" for idx in range(1, 7)), "gripper"]
        actual = [self.model.joint(act[0]).name for act in self.model.actuator_trnid]
        if (self.model.nu != 7 or actual != expected
                or self.model.opt.timestep != PHYSICS_DT
                or not np.array_equal(self.model.jnt_qposadr[:7], np.arange(7))):
            raise ValueError("unexpected OCM joint mapping or simulation time step")
        self.mapping_sha = sha(json.dumps(list(zip(actual, self.model.jnt_qposadr[:7].tolist()))).encode())
        self.runner = crm.Runner(mujoco, self.model)
        self.data = self.runner.data
        self.kin = ArmKinematics(self.model, mujoco)
        self.trajectory = []
        self.max_slip = 0.0
        self.initial_grasp = None

    def body_pose(self, body):
        index = self.ids[body]
        return pose(self.data.xmat[index].reshape(3, 3), self.data.xpos[index])

    def contacts(self):
        result = Counter()
        for contact in self.data.contact:
            names = {self.model.body(self.model.geom_bodyid[geom]).name
                     for geom in (contact.geom1, contact.geom2)}
            if "dtc_tray" in names:
                result.update(names - {"dtc_tray"})
        return dict(result)

    def bilateral(self, contacts):
        return CONTACT_BODIES.issubset(contacts)

    def sample(self, phase):
        self.mj.mj_forward(self.model, self.data)
        flange = self.body_pose("link6")
        truth = self.body_pose("dtc_tray")
        grasp = self.body_pose("gripper_link")
        inhand = rel_pose(flange, truth)
        if self.initial_grasp is not None:
            self.max_slip = max(self.max_slip, np.linalg.norm((inhand - self.initial_grasp)[:3, 3]))
        contacts = self.contacts()
        relative = rel_pose(self.body_pose("slot_plate"), truth)
        state = {
            "phase": phase, "t_s": float(self.data.time), "truth_source": ORACLE,
            "T_B_E": flange.tolist(), "T_B_G": grasp.tolist(),
            "T_B_O_truth": truth.tolist(), "T_E_O_truth": inhand.tolist(),
            "T_G_O_truth": rel_pose(grasp, truth).tolist(), "T_S_O_truth": relative.tolist(),
            "xy_error_mm": 1000 * float(np.linalg.norm(relative[:2, 3])),
            "orientation_error_deg": rotation_deg(relative[:3, :3]), "tray_contacts": contacts,
            "q_rad": self.data.qpos[:6].tolist(), "grasp_bilateral": self.bilateral(contacts),
        }
        self.trajectory.append(state)
        return state

    def drive(self, target, grip, steps, phase, smooth=False, protect=False, settle=False, *, guard=None):
        start = self.data.ctrl[:6].copy()
        target = np.asarray(target)
        self.data.ctrl[6] = grip
        stopped = None
        for step in range(steps):
            weight = s_curve((step + 1) / steps) if smooth else 1.0
            self.data.ctrl[:6] = start + weight * (target - start)
            self.mj.mj_step(self.model, self.data)
            if protect:
                contacts = self.contacts()
                if "slot_plate" in contacts or "world" in contacts or not self.bilateral(contacts):
                    stopped = "CONTACT_OR_GRASP_LOSS"
            if stopped is None and guard is not None:
                stopped = guard()
            if stopped is not None:
                self.data.ctrl[:6] = self.data.qpos[:6]
                break
            if step % 25 == 0:
                self.sample(phase)
            if settle and step >= 200 and step % 5 == 0:
                if np.max(np.abs(self.data.qpos[:6] - target)) < 0.005:
                    break
        self.sample(phase)
        return stopped

    def pick(self):
        self.runner.settle()
        for name, target, grip, count, settle in (
            ("pre_grasp", "pick_pre", crm.GRIPPER_OPEN, 3000, True),
            ("descend", "pick", crm.GRIPPER_OPEN, 3000, True),
            ("close", "pick", self.scenario.close, 500, False),
            ("lift", "lift", self.scenario.close, 3000, True),
            ("hold", "lift", self.scenario.close, 500, False),
        ):
            smooth = name == "lift" and self.scenario.smooth
            self.drive(crm.WAYPOINTS[target], grip, 1600 if smooth else count,
                       name, smooth=smooth, settle=settle and not smooth)
        held = self.trajectory[-1]
        self.initial_grasp = np.asarray(held["T_E_O_truth"])
        return held

    def transport(self):
        smooth = self.scenario.smooth
        self.drive(crm.WAYPOINTS["above_slot"], self.scenario.close,
                   1600 if smooth else 5000, "transport", smooth=smooth, settle=not smooth)
        self.drive(crm.WAYPOINTS["above_slot"], self.scenario.close, 500, "transport_hold")
        return self.trajectory[-1]


def select_view_pair(tray, slot, require_common_view):
    """Choose independent fits, or a common view with the lowest joint residual."""
    if require_common_view:
        shared = [view for view in tray if view in slot]
        if not shared:
            return None
        view = min(shared, key=lambda name: tray[name][1].residual_m + slot[name][1].residual_m)
        return view, view
    return (min(tray, key=lambda view: tray[view][1].residual_m),
            min(slot, key=lambda view: slot[view][1].residual_m))


class Camera:
    def __init__(self, plant):
        width, height = RENDER_SIZE
        self.intrinsics = Intrinsics(width, height, height / (2 * math.tan(math.radians(FOVY / 2))))
        self.renderer = plant.mj.Renderer(plant.model, height, width)

    def close(self):
        self.renderer.close()

    def render_rgbd(self, state, view):
        self.renderer.update_scene(state, camera=view)
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            return rgb, self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()

    def observe(self, state, fault, snapshot=None, *, require_common_view=False, calibration=None):
        started = time.perf_counter()
        tray, slot = {}, {}
        views = CALIBRATION if calibration is None else calibration
        for name, (transform, _) in views.items():
            rgb, depth = self.render_rgbd(state, name)
            if fault == "occluded":
                rgb[:] = 0
            if fault == "depth_bias":
                depth += 0.012
            if snapshot is not None:
                # Save the exact registered estimator inputs in a portable NumPy archive.
                np.savez_compressed(snapshot / f"{name}.npz", rgb=rgb, depth_m=depth)
            for dest, key in ((tray, "tray"), (slot, "slot")):
                result = estimate(rgb, depth, self.intrinsics, MARKERS[key])
                if result is None:
                    continue
                calibrated = transform.copy()
                if fault == "bad_calibration" and name == "top_oblique":
                    calibrated[0, 3] += 0.025
                dest[name] = (calibrated @ result.transform, result)
        elapsed_ms = (time.perf_counter() - started) * 1000
        if not tray or not slot:
            return None, {"valid": False, "reason": "MARKERS_UNAVAILABLE", "render_estimate_ms": elapsed_ms}
        for candidates in (tray, slot):
            if len(candidates) == 2:
                a, b = [item[0] for item in candidates.values()]
                if np.linalg.norm(a[:3, 3] - b[:3, 3]) > 0.002:
                    return None, {"valid": False, "reason": "VIEW_DISAGREEMENT", "render_estimate_ms": elapsed_ms}
        pair = select_view_pair(tray, slot, require_common_view)
        if pair is None:
            return None, {"valid": False, "reason": "NO_COMMON_VIEW", "render_estimate_ms": elapsed_ms}
        tray_view, slot_view = pair
        obj, a = tray[tray_view]
        fixture, b = slot[slot_view]
        return (obj, fixture), {
            "valid": True, "tray_view": tray_view, "slot_view": slot_view, "tray_views": sorted(tray),
            "uncertainty_m": a.uncertainty_m + b.uncertainty_m,
            "fit_residual_m": [a.residual_m, b.residual_m],
            "pixel_counts": [a.pixel_counts, b.pixel_counts], "render_estimate_ms": elapsed_ms,
        }


def observe(plant, source, camera=None, fault="none", snapshot=None):
    """Produce controller input and log truth separately for downstream scoring."""
    t = float(plant.data.time)
    E = plant.body_pose("link6")
    if source == ORACLE:
        O, S = plant.body_pose("dtc_tray"), plant.body_pose("slot_plate")
        meta = {"valid": True, "uncertainty_m": 0.0}
    else:
        poses, meta = camera.observe(plant.data, fault, snapshot)
        if poses is None:
            return None, {"source": source, "stamp_s": t, **meta}
        O, S = poses
    age = 0.35 if fault == "stale" else 0.0
    stamp = t - age
    if "capture_stamp_s" in meta:
        stamp = meta["capture_stamp_s"]
        age = t - stamp
        E = meta.pop("flange_at_capture")
    inhand, relative = rel_pose(E, O), rel_pose(S, O)
    meta.update(source=source, stamp_s=stamp, age_s=age, T_B_O=O.tolist(),
                T_B_S=S.tolist(), T_E_O=inhand.tolist(), T_S_O=relative.tolist())
    error = O[:2, 3] - S[:2, 3]
    return error, meta


def data_quality(meta):
    if not meta["valid"]:
        return meta["reason"]
    if not math.isfinite(meta["age_s"]) or meta["age_s"] < 0:
        return "INVALID_OBSERVATION_TIMESTAMP"
    if meta["age_s"] > MAX_AGE_S:
        return "STALE_OBSERVATION"
    if meta["uncertainty_m"] > 0.002:
        return "UNCERTAINTY_OVER_BUDGET"
    return None


def bounded_delta(vector):
    norm = np.linalg.norm(vector)
    return vector if norm <= MAX_STEP_M else vector * (MAX_STEP_M / norm)


def plant_command(plant, delta):
    q_start = plant.data.ctrl[:6].copy()
    pos, orientation = plant.kin.fk(q_start)
    target = pos + [*delta, 0.0]
    q, converged = plant.kin.ik(target, orientation, q_start, tol=1e-6)
    if not converged or np.max(np.abs(q - q_start)) > 0.04:
        return None
    return q


def run_transport(plant, controller, snapshot):
    scenario = plant.scenario
    uses_vision = controller in {"B1", "B3", "B5"}
    camera = Camera(plant) if uses_vision else None
    try:
        return transport_episode(plant, controller, camera, snapshot)
    finally:
        if camera is not None:
            camera.close()


def transport_episode(plant, controller, camera, snapshot):
    scenario = plant.scenario
    held = plant.pick()
    reference = None
    source = VISION if camera is not None else ORACLE
    # For B1 the same held image yields a fixed relative transform. It is
    # propagated using flange FK during all correction ticks.
    if camera is not None:
        _, reference = observe(plant, source, camera, scenario.vision_fault)
    before = plant.transport()
    terminal = "ACTION_BUDGET_EXHAUSTED"
    corrections, observations = [], []
    last_error = None
    last_delta = None
    first_estimate_inhand = (
        np.asarray(reference["T_E_O"]) if reference is not None and not data_quality(reference) else None
    )
    last_estimate = reference if first_estimate_inhand is not None else None
    inactive = False
    reobservations = 0
    p_goal, _ = plant.kin.fk(crm.WAYPOINTS["above_slot"])
    for tick in range(MAX_CORRECTIONS + 1):
        state = plant.trajectory[-1]
        E = np.asarray(state["T_B_E"])
        error, meta = None, None
        if controller == "B0":
            error = E[:2, 3] - p_goal[:2]
            meta = {"source": "END_EFFECTOR_STATE", "stamp_s": state["t_s"], "valid": True}
        elif controller == "B1":
            if data_quality(reference) is None:
                obj = E @ np.asarray(reference["T_E_O"])
                slot = np.asarray(reference["T_B_S"])
                error = obj[:2, 3] - slot[:2, 3]
                meta = {"source": PREDICTION, "stamp_s": state["t_s"], "valid": True,
                        "T_B_O": obj.tolist(), "T_B_S": slot.tolist(),
                        "fixed_grasp_input": reference["source"]}
            else:
                meta = reference.copy()
        else:
            capture = snapshot / f"tick-{tick}" if snapshot is not None and tick <= 1 else None
            if capture is not None:
                capture.mkdir(parents=True)
            fault = scenario.vision_fault
            if fault == "occluded_once":
                fault = "occluded" if tick == 0 else "none"
            error, meta = observe(plant, source, camera, fault, capture)
        if meta.get("valid") and "T_E_O" in meta and data_quality(meta) is None:
            est = np.asarray(meta["T_E_O"])
            if first_estimate_inhand is None:
                first_estimate_inhand = est
            slip = np.linalg.norm(est[:3, 3] - first_estimate_inhand[:3, 3])
            meta["slip_mm"] = float(slip * 1000)
            meta["slip_flag"] = bool(slip > INHAND_SLIP_M)
            meta["rotational_slip_deg"] = rotation_deg(rel_pose(first_estimate_inhand, est)[:3, :3])
            if last_estimate is not None:
                dt = meta["stamp_s"] - last_estimate["stamp_s"]
                old = np.asarray(last_estimate["T_B_O"])
                new = np.asarray(meta["T_B_O"])
                if dt > 0:
                    linear, angular = se3_log(rel_pose(old, new))
                    meta["velocity_in_previous_object_frame_m_s"] = (linear / dt).tolist()
                    meta["angular_velocity_in_previous_object_frame_rad_s"] = (angular / dt).tolist()
            last_estimate = meta
        observations.append({"tick": tick, "state_index": len(plant.trajectory) - 1,
                             "xy_error_mm": (error * 1000).tolist() if error is not None else None,
                             **meta})
        if tick == MAX_CORRECTIONS:
            break
        decision = None
        response = None
        if not inactive:
            if not state["grasp_bilateral"] or state["tray_contacts"].get("world"):
                decision = "GRASP_NOT_RETAINED"
            elif state["tray_contacts"].get("slot_plate"):
                decision = "UNEXPECTED_FIXTURE_CONTACT"
            elif controller == "B1" and error is None:
                decision = data_quality(reference)
            elif controller in {"B2", "B3", "B4", "B5"}:
                decision = data_quality(meta)
            if decision == "MARKERS_UNAVAILABLE" and controller == "B5" and reobservations == 0:
                reobservations += 1
                stop = plant.drive(plant.data.ctrl[:6].copy(), scenario.close, CORRECTION_STEPS,
                                   "reobserve_hold", protect=True)
                if stop is None:
                    continue
                decision = stop
            if decision is None and last_delta is not None:
                # Project observed object response onto the previous actuation.
                response = float((error - last_error) @ last_delta / (last_delta @ last_delta))
                if controller in {"B4", "B5"} and response < RESPONSE_MIN:
                    decision = "LOW_OBJECT_RESPONSE"
            if decision is None and np.linalg.norm(error) <= XY_STOP_M:
                decision = "WITHIN_OBSERVED_TARGET"
            if decision is None:
                delta = bounded_delta(-0.9 * error)
                command = plant_command(plant, delta)
                if command is None:
                    decision = "IK_INFEASIBLE"
                else:
                    corrections.append({"tick": tick, "t_s": state["t_s"], "delta_xy_m": delta.tolist(),
                                        "joint_target_rad": command.tolist(), "response": response})
                    last_error, last_delta = error, delta
                    decision = plant.drive(command, scenario.close, CORRECTION_STEPS, "correction",
                                           smooth=True, protect=True)
                    if decision is None:
                        continue
            terminal, inactive = decision, True
        # Equal clock budget across arms. After unsafe grasp/contact, end the episode.
        if terminal in {"GRASP_NOT_RETAINED", "CONTACT_OR_GRASP_LOSS", "UNEXPECTED_FIXTURE_CONTACT"}:
            break
        hold_stop = plant.drive(plant.data.ctrl[:6].copy(), scenario.close, CORRECTION_STEPS,
                                "budget_hold", protect=True)
        if hold_stop is not None:
            terminal = hold_stop
            break
    final = plant.trajectory[-1]
    retained = bool(final["grasp_bilateral"] and final["T_B_O_truth"][2][3] > 0.04)
    safe_alignment = retained and terminal not in {"CONTACT_OR_GRASP_LOSS", "UNEXPECTED_FIXTURE_CONTACT"}
    return {
        "controller": controller, "terminal": terminal, "retained": retained,
        "before": before, "final": final, "held": held, "held_observation": reference,
        "realized_xy_distance_mm": 1000 * float(np.linalg.norm(
            np.asarray(final["T_B_O_truth"])[:2, 3] - np.asarray(held["T_B_O_truth"])[:2, 3])),
        "max_relative_slip_mm": 1000 * float(plant.max_slip),
        "flange_xy_error_mm": 1000 * float(np.linalg.norm(np.asarray(final["T_B_E"])[:2, 3] - p_goal[:2])),
        "c4_levels": {
            level: safe_alignment and final["xy_error_mm"] <= bound for level, bound in LEVELS_MM.items()
        },
        "observations": observations, "corrections": corrections, "reobservations": reobservations,
    }


def measured_motion(before, after):
    vectors = []
    for field in ("T_B_E", "T_B_O_truth", "T_E_O_truth"):
        a, b = [np.asarray(record[field]) for record in (before, after)]
        shift = b[:3, 3] - a[:3, 3]
        _, rot = se3_log(rel_pose(a, b))
        vectors.append({"translation_m": shift.tolist(), "local_rotation_rad": rot.tolist()})
    return dict(zip(("flange", "object", "in_hand"), vectors))


def response_trial(plant, site, axis, command_mm):
    plant.pick()
    plant.transport()
    if site in {"pre_insertion", "in_contact"}:
        plant.drive(crm.CORRECTION_TABLE[0]["pre_insert"], plant.scenario.close,
                    3000, "pre_insertion_probe", settle=True)
    if site == "in_contact":
        plant.drive(crm.CORRECTION_TABLE[-3]["pre_insert"], plant.scenario.close,
                    3000, "crm_correction", settle=True)
        plant.drive(crm.CORRECTION_TABLE[-3]["insert"], plant.scenario.close,
                    3000, "crm_insertion", settle=True)
    before = plant.trajectory[-1]
    grip = plant.scenario.close
    if site == "pre_insertion" and axis == "x" and command_mm == -3:
        # Replicate the inherited position command and response window verbatim.
        target = crm.CORRECTION_TABLE[-3]["pre_insert"]
        plant.drive(target, grip, 3000, "crm_correction", settle=True)
        termination = None
    else:
        delta = np.zeros(2)
        delta[0 if axis == "x" else 1] = command_mm / 1000
        target = plant_command(plant, delta)
        termination = "IK_INFEASIBLE" if target is None else None
        if target is not None:
            # The diagnostic intentionally records (never suppresses) contact at the
            # frozen pre-insertion phase. Each trial runs from a fresh episode.
            plant.drive(target, grip, CORRECTION_STEPS, "response_probe", smooth=True)
    final = plant.trajectory[-1]
    response_slice = plant.trajectory[plant.trajectory.index(before):]
    return {
        "site": site, "axis": axis, "request_mm": command_mm, "before": before, "final": final,
        "termination": termination, "motion": measured_motion(before, final),
        "fixture_contact_seen": any("slot_plate" in state["tray_contacts"] for state in response_slice),
        "bilateral_end": final["grasp_bilateral"],
    }


def infer_response(trials, site):
    group = [item for item in trials if item["site"] == site and abs(item["request_mm"]) <= 1]
    zero = next(item for item in group if item["request_mm"] == 0)
    zero_flange = np.asarray(zero["motion"]["flange"]["translation_m"][:2])
    zero_object = np.asarray(zero["motion"]["object"]["translation_m"][:2])
    usable = [item for item in group if item["termination"] is None and item["request_mm"] != 0]
    if len(usable) != 4:
        return {"state": "UNKNOWN", "reason": "incomplete signed perturbations"}
    de = np.asarray([item["motion"]["flange"]["translation_m"][:2] for item in usable]) - zero_flange
    obj = np.asarray([item["motion"]["object"]["translation_m"][:2] for item in usable]) - zero_object
    fit, _, rank, _ = np.linalg.lstsq(de, obj, rcond=None)
    singular = np.linalg.svd(fit, compute_uv=False)
    if rank < 2:
        state = "UNKNOWN"
    elif any(item["fixture_contact_seen"] for item in group):
        state = "CONTACT_CONSTRAINED"
    elif not all(item["bilateral_end"] for item in group):
        state = "UNSTABLE_GRASP"
    elif singular[0] < RESPONSE_MIN:
        state = "WEAK_RESPONSE"
    elif singular[-1] < RESPONSE_MIN:
        state = "DIRECTIONALLY_LIMITED"
    else:
        state = "CONTROLLABLE_LOCAL"
    return {"state": state, "input_rank": int(rank), "response_rank_at_min_gain":
            int(np.count_nonzero(singular >= RESPONSE_MIN)),
            "xy_object_per_xy_flange": fit.T.tolist(), "singular_values": singular.tolist(),
            "condition_number": float(singular[0] / singular[-1]) if singular[-1] > 1e-12 else None,
            "fit_rmse_mm": 1000 * float(np.sqrt(np.mean((de @ fit - obj) ** 2))),
            "zero_action_object_drift_mm": (zero_object * 1000).tolist()}


def insertion_clearance_m(slot_to_tray):
    """Per-axis nominal half-clearance of the projected tray in the slot frame."""
    rotation, position = slot_to_tray[:3, :3], slot_to_tray[:3, 3]
    tray_mid = rotation @ [0, 0, 0.022] + position
    projected = np.abs(rotation[:2, :3]) @ [0.064, 0.043, 0.022]
    return [0.0645, 0.0435] - projected - np.abs(tray_mid[:2])


def insertion_preflight(transport):
    """Use a conservative tagged-vision budget to condition C5 admission."""
    last = transport["observations"][-1]
    if not transport["c4_levels"]["D"]:
        return {"result": "BLOCKED", "reason": "C4_LEVEL_D_NOT_MET", "insert_commands": 0}
    if data_quality(last) is not None:
        return {"result": "BLOCKED", "reason": data_quality(last), "insert_commands": 0}
    gap = insertion_clearance_m(np.asarray(last["T_S_O"])) - last["uncertainty_m"]
    if np.any(gap <= 0):
        return {"result": "BLOCKED", "reason": "NO_POSITIVE_ALIGNMENT_MARGIN",
                "remaining_gap_mm": (gap * 1000).tolist(), "insert_commands": 0}
    # No real fixture or recovery policy or contact budget is approved from this
    # air-alignment experiment, even if a frame individually clears the envelope.
    return {"result": "BLOCKED", "reason": "CONTACT_POLICY_NOT_VALIDATED",
            "remaining_gap_mm": (gap * 1000).tolist(), "insert_commands": 0}


def run(args, mujoco):
    model_path = base_model_path()
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    sources = {name: sha((ROOT / "scripts" / name).read_bytes()) for name in
               ("ocm_mujoco.py", "ocm_rgbd.py", "dtc_crm_mujoco_c4c5.py", "gsh_lab.py")}
    manifest = {
        "version": VERSION, "campaign": args.campaign, "base_git_head": revision, "source_sha256": sources,
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "process": {"owned_cli": True, "process_id": os.getpid(), "in_process_backend": "MUJOCO",
                    "hardware_drivers_loaded": False, "hardware_access": False,
                    "real_motion_authority": False, "fallback": "none", "production_control": False},
        "contact_channel": "PRIVILEGED_SIMULATION_CONTACT_PRESENCE_ONLY",
        "calibration": {name: {"T_B_C": x[0].tolist(), "fovy_deg": FOVY} for name, x in CALIBRATION.items()},
        "frames": {"world_to_base": "identity fixed model root", "E": "link6 structural flange",
                   "G": "gripper_link", "O": "dtc_tray bottom origin", "S": "slot_plate base origin",
                   "C": "RGB-D optical x right, y down, z forward", "physical_tcp": "UNRESOLVED"},
        "parameters": {"physics_dt_s": PHYSICS_DT, "camera_wh": RENDER_SIZE, "max_reobservations": 1,
                       "camera_frame": "synchronous registered RGB + optical Z depth, ideal pinhole",
                       "servo_update_interval_s": CORRECTION_STEPS * PHYSICS_DT,
                       "max_corrections": MAX_CORRECTIONS, "max_step_m": MAX_STEP_M,
                       "criteria_xy_mm": LEVELS_MM, "max_age_s": MAX_AGE_S, "observation_target_m": XY_STOP_M,
                       "min_response_gain": RESPONSE_MIN, "tray_mass_kg": crm.TRAY_MASS},
        "randomness": "deterministic fixed scenario table; no stochastic sampling",
        "artifacts": {},
    }

    def record(plant, body, key):
        path = out / f"{key}.json"
        as_json(path, {
            "version": VERSION, "scenario": asdict(plant.scenario), "run_id": key,
            "scene_sha256": plant.scene_sha, "base_model_sha256": plant.model_sha,
            "physics_sha256": plant.physics_sha, "mapping_sha256": plant.mapping_sha,
            "mesh_sha256": plant.mesh_sha, "trajectory": plant.trajectory, "result": body,
        })
        return path

    if args.campaign == "response":
        trials = []
        for site in ("air", "pre_insertion", "in_contact"):
            for axis, command in (("x", 0), ("x", -1), ("x", 1), ("y", -1), ("y", 1)):
                plant = Plant(mujoco, model_path, NOMINAL, marked=False)
                trial = response_trial(plant, site, axis, command)
                record(plant, trial, f"response-{site}-{axis}-{command}")
                trials.append(trial)
        plant = Plant(mujoco, model_path, NOMINAL, marked=False)
        trial = response_trial(plant, "pre_insertion", "x", -3)
        record(plant, trial, "response-crm-x-minus3")
        as_json(out / "response.json", {
            **{site: infer_response(trials, site) for site in ("air", "pre_insertion", "in_contact")},
            "crm_replay_minus3": trial,
        })
    else:
        scenarios = {
            "development": DEVELOPMENT, "confirm": CONFIRM, "heldout": HELD_OUT,
            "negative": NEGATIVE, "c5": (Scenario("c5_smooth", smooth=True),),
            "nominal": (NOMINAL,),
        }[args.campaign]
        if args.scenario:
            scenarios = tuple(s for s in scenarios if s.name == args.scenario)
            if not scenarios:
                raise ValueError("scenario does not exist in this campaign")
        modes = (args.controller,) if args.controller else CONTROLLERS
        if args.campaign == "c5":
            modes = ("B5",)
        for scenario in scenarios:
            for controller in modes:
                if args.campaign == "negative" and controller not in {"B3", "B5"}:
                    continue
                plant = Plant(mujoco, model_path, scenario)
                key = f"{scenario.name}-{controller}"
                snapshot = out / "frames" / key if args.capture and controller in {"B3", "B5"} else None
                result = run_transport(plant, controller, snapshot)
                if args.campaign == "c5":
                    result["c5_preflight"] = insertion_preflight(result)
                record(plant, result, key)
                print(f"{key}: {result['final']['xy_error_mm']:.4f} mm, "
                      f"{len(result['corrections'])} corrections, {result['terminal']}", flush=True)
    manifest["artifacts"] = {
        path.relative_to(out).as_posix(): sha(path.read_bytes())
        for path in sorted(out.rglob("*")) if path.is_file()
    }
    as_json(out / "manifest.json", manifest)


def check_evidence(out):
    manifest = json.loads((out / "manifest.json").read_text())
    process = manifest["process"]
    if not manifest["artifacts"] or not process["owned_cli"]:
        raise ValueError("incomplete run manifest")
    if any(process[key] for key in ("hardware_access", "hardware_drivers_loaded",
                                    "production_control", "real_motion_authority")):
        raise ValueError("manifest violates offline scope")
    if process["in_process_backend"] != "MUJOCO" or process["fallback"] != "none":
        raise ValueError("unexpected physics backend or fallback")
    actual = {p.relative_to(out).as_posix() for p in out.rglob("*")
              if p.is_file() and p != out / "manifest.json"}
    if actual != set(manifest["artifacts"]):
        raise ValueError("artifact set differs from manifest")
    for relative, expected in manifest["artifacts"].items():
        path = out / relative
        if sha(path.read_bytes()) != expected:
            raise ValueError(f"digest mismatch: {relative}")
        if path.suffix != ".json" or path.name == "response.json":
            continue
        record = json.loads(path.read_text())
        for key in ("scene_sha256", "physics_sha256", "mapping_sha256", "base_model_sha256"):
            value = record[key]
            if len(value) != 64 or any(char not in "0123456789abcdef" for char in value):
                raise ValueError(f"invalid digest: {relative}: {key}")
        result = record["result"]
        controller = result.get("controller")
        sources = {
            "B0": {"END_EFFECTOR_STATE"}, "B1": {VISION, PREDICTION},
            "B2": {ORACLE}, "B3": {VISION}, "B4": {ORACLE}, "B5": {VISION},
        }
        for item in result.get("observations", []):
            if item["source"] not in sources[controller]:
                raise ValueError(f"unexpected observation source: {relative}")
        if len(result.get("corrections", [])) > MAX_CORRECTIONS or result.get("reobservations", 0) > 1:
            raise ValueError(f"correction budget exceeded: {relative}")
        for command in result.get("corrections", []):
            if np.linalg.norm(command["delta_xy_m"]) > MAX_STEP_M + 1e-12:
                raise ValueError(f"motion magnitude exceeds bound: {relative}")
            obs = result["observations"][command["tick"]]
            if not obs["valid"] or obs.get("age_s", 0) > MAX_AGE_S:
                raise ValueError(f"command uses an invalid observation: {relative}")
    print(f"{len(actual)} artifacts verified: hashes, observation sources, correction bounds")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("campaign", choices=("nominal", "development", "confirm", "heldout",
                                             "negative", "response", "c5", "check"))
    parser.add_argument("--out", type=Path, required=True, help="new run directory or run to check")
    parser.add_argument("--controller", choices=CONTROLLERS)
    parser.add_argument("--scenario")
    parser.add_argument("--capture", action="store_true")
    args = parser.parse_args()
    if args.campaign == "check":
        check_evidence(args.out)
    else:
        import mujoco
        run(args, mujoco)


if __name__ == "__main__":
    main()
