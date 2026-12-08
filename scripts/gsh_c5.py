#!/usr/bin/env python3
"""Continue qualifying B9 carries into the measured MuJoCo insertion pocket."""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import csv
from dataclasses import asdict
from functools import partial
import gzip
import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np

import dtc_crm_mujoco_c4c5 as dtc
import gsh_confirm2
import gsh_lab as lab


CANDIDATE = "B9_selfcentering_smooth"
SEAT_Z_TOLERANCE_MM = 0.8  # DTC-CRM seat-depth criterion.
VERIFY_SEAT_STEPS = 500
MAX_PRE_INSERTION_X_OFFSET_MM = 0.10
MAX_FIXTURE_X_OFFSET_MM = 0.10
FLOOR = "plate_base"
RIM = ("plate_rim_px", "plate_rim_nx", "plate_rim_py", "plate_rim_ny")
SEAT_WAYPOINTS = dtc.CORRECTION_TABLE[0]
DESCENTS = ("nominal", "vertical", "floor_stop", "xy_feedback", "xy_pitch_feedback")
VERTICAL_DURATION_S = 1.2
TRACE_PHASES = ("transport_settle", "pre_insertion", "seating", "verify_seat")
TRACE_NAME = "pocket-trace.csv.gz"
TRACE_COLUMNS = (
    "time_s", "phase", "floor_active", "rim_active",
    "ee_x_m", "ee_y_m", "ee_z_m", "tray_x_m", "tray_y_m", "tray_z_m",
    "relative_x_m", "relative_y_m", "relative_z_m",
    "relative_qw", "relative_qx", "relative_qy", "relative_qz",
    "ee_qw", "ee_qx", "ee_qy", "ee_qz",
)
XY_FEEDBACK = {
    "proportional_gain": 2.0,
    "integral_gain_per_s": 8.0,
    "integral_limit_m": 0.004,
    "correction_limit_m": 0.006,
    "joint_correction_limit_rad": 0.04,
    "jacobian_damping": 0.02,
}
PITCH_FEEDBACK = {
    "proportional_gain": 3.0,
    "integral_gain_per_s": 12.0,
    "integral_limit_rad": math.radians(1.0),
    "correction_limit_rad": math.radians(2.0),
}
SEAT_ROLL_FEEDBACK = {
    "proportional_gain": 3.0,
    "integral_gain_per_s": 12.0,
    "integral_limit_rad": math.radians(0.25),
    "correction_limit_rad": math.radians(0.30),
    "axis": "world X component of the end-effector orientation error",
    "reference": "simulated end-effector orientation after pre-insertion settles",
    "active_phases": ["seating", "verify_seat"],
}


def _write(path: Path, report: dict) -> None:
    with path.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def measured_model(config, out_dir, *, fixture_x_offset_mm=0.0):
    import mujoco

    if config.include_slot:
        raise ValueError("measured pocket and legacy slot cannot coexist")
    plate = dtc.PLATE_BLOCK.format(x=dtc.SLOT_X + fixture_x_offset_mm / 1000)
    scene = lab.build_model_text(config).replace("</worldbody>", plate + "</worldbody>")
    digest = hashlib.sha256(scene.encode()).hexdigest()
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"measured_pocket_{digest[:16]}.xml"
    path.write_text(scene, encoding="utf-8")
    return mujoco.MjModel.from_xml_path(str(path)), path


class PocketLogger(lab.RunLogger):
    """Count active tray-to-pocket pairs at each physics step."""

    def __init__(self, *args, trace_writer=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.trace_writer = trace_writer
        self.ee_inverse_quat = np.zeros(4)
        self.tray_relative_quat = np.zeros(4)

    def setup(self):
        super().setup()
        self.floor = self.m.geom(FLOOR).id
        self.rim = {self.m.geom(name).id for name in RIM}
        self.contacts = {}

    def active_contacts(self):
        found = set()
        for contact in self.d.contact:
            if contact.efc_address < 0:
                continue
            first, second = contact.geom1, contact.geom2
            if self.m.geom_bodyid[first] == self.f.tray:
                found.add(second)
            elif self.m.geom_bodyid[second] == self.f.tray:
                found.add(first)
        return {"floor": self.floor in found, "rim": bool(self.rim & found)}

    def step(self, phase):
        contacts = self.active_contacts()
        for kind, active in contacts.items():
            if active:
                entry = self.contacts.setdefault(phase, {}).setdefault(
                    kind, {"steps": 0, "first_time_s": round(float(self.d.time), 6)},
                )
                entry["steps"] += 1
        if self.trace_writer is not None and phase in TRACE_PHASES:
            ee = self.d.xpos[self.f.ee]
            tray = self.d.xpos[self.f.tray]
            rotation = self.d.xmat[self.f.ee].reshape(3, 3)
            local = rotation.T @ (tray - ee)
            self.mj.mju_negQuat(self.ee_inverse_quat, self.d.xquat[self.f.ee])
            self.mj.mju_mulQuat(
                self.tray_relative_quat, self.ee_inverse_quat, self.d.xquat[self.f.tray],
            )
            self.trace_writer.writerow((
                round(float(self.d.time), 6), phase, int(contacts["floor"]), int(contacts["rim"]),
                *ee, *tray, *local, *self.tray_relative_quat, *self.d.xquat[self.f.ee],
            ))
        super().step(phase)


def _seat_state(logger):
    x, y, bottom = map(float, logger.d.xpos[logger.f.tray])
    slot_x, slot_y = map(float, logger.d.geom_xpos[logger.floor, :2])
    lateral = 1000 * math.hypot(x - slot_x, y - slot_y)
    height_error = 1000 * (bottom - dtc.POCKET_FLOOR)
    contact = logger.active_contacts()
    return {
        "bottom_m": bottom,
        "error_from_pocket_floor_mm": height_error,
        "lateral_error_mm": lateral,
        "active_contacts": contact,
        "floor_supported_and_aligned": contact["floor"]
        and abs(height_error) <= SEAT_Z_TOLERANCE_MM
        and lateral <= lab.LEVELS_MM["D"],
    }


def _first_contact_control(model, mujoco, offset_x_mm):
    """Check named contact detection with a kinematic descent, ending on contact."""
    data = mujoco.MjData(model)
    frames = lab.Frames(model, mujoco)
    logger = PocketLogger(model, data, mujoco, frames)
    logger.setup()
    q = frames.tray_qadr
    slot_x, slot_y = model.body("slot_plate").pos[:2]
    data.qpos[q:q + 3] = [slot_x + offset_x_mm / 1000, slot_y, 0.02]
    data.qpos[q + 3:q + 7] = [1, 0, 0, 0]
    for height_100um in range(200, 39, -1):
        data.qpos[q + 2] = height_100um / 10000
        mujoco.mj_forward(model, data)
        contacts = logger.active_contacts()
        if any(contacts.values()):
            return {
                "offset_x_mm": offset_x_mm,
                "first_contact_height_mm": height_100um / 10,
                "active_contacts": contacts,
            }
    return {"offset_x_mm": offset_x_mm, "first_contact_height_mm": None, "active_contacts": contacts}


def _bounded_pi(error, integral, dt, kp, ki, integral_limit, correction_limit):
    proportional = kp * error
    candidate = np.clip(integral + ki * dt * error, -integral_limit, integral_limit)
    unbounded = proportional + candidate
    saturating_outward = (np.abs(unbounded) > correction_limit) & (unbounded * error > 0)
    integral = np.where(saturating_outward, integral, candidate)
    unbounded = proportional + integral
    return np.clip(unbounded, -correction_limit, correction_limit), integral, np.abs(unbounded) > correction_limit


class EndEffectorXYFeedback:
    """Bounded simulated XY feedback with optional pitch and seating roll corrections."""

    def __init__(self, logger, anchor_xy, *, reference_rotation=None):
        self.logger = logger
        self.anchor_xy = anchor_xy.copy()
        self.reference_rotation = None if reference_rotation is None else reference_rotation.copy()
        self.integral = np.zeros(2)
        self.pitch_integral = 0.0
        self.roll_integral = 0.0
        self.roll_reference_rotation = None
        self.jacobian = np.zeros((6, logger.m.nv))
        self.regularizer = XY_FEEDBACK["jacobian_damping"] ** 2 * np.eye(6)
        self.correction = np.zeros(6)
        joint_limits = logger.m.jnt_range[:6]
        actuator_limits = logger.m.actuator_ctrlrange[:6]
        self.lower = np.maximum(joint_limits[:, 0], actuator_limits[:, 0])
        self.upper = np.minimum(joint_limits[:, 1], actuator_limits[:, 1])
        self.measurements = {
            "command_updates": 0,
            "xy_limit_steps": 0,
            "joint_limit_steps": 0,
            "peak_applied_joint_correction_rad": 0.0,
        }
        if self.reference_rotation is not None:
            self.measurements.update(pitch_limit_steps=0, peak_pitch_error_rad=0.0, peak_pitch_correction_rad=0.0)

    def enable_seat_roll_feedback(self):
        self.roll_reference_rotation = self.logger.d.xmat[self.logger.f.ee].reshape(3, 3).copy()
        self.roll_measurements = {
            "command_updates": 0, "limit_steps": 0, "peak_error_rad": 0.0, "peak_correction_rad": 0.0,
        }
        return self.roll_measurements

    def __call__(self, target):
        logger = self.logger
        logger.mj.mj_kinematics(logger.m, logger.d)
        logger.mj.mj_comPos(logger.m, logger.d)
        error = self.anchor_xy - logger.d.xpos[logger.f.ee, :2]
        dt = logger.m.opt.timestep
        self.correction[:2], self.integral, xy_limited = _bounded_pi(
            error, self.integral, dt, XY_FEEDBACK["proportional_gain"],
            XY_FEEDBACK["integral_gain_per_s"], XY_FEEDBACK["integral_limit_m"],
            XY_FEEDBACK["correction_limit_m"],
        )
        if self.reference_rotation is not None:
            actual = logger.d.xmat[logger.f.ee].reshape(3, 3)
            angle, axis = lab._axis_angle(self.reference_rotation @ actual.T)
            error_y = float(angle * axis[1])
            correction_y, self.pitch_integral, pitch_limited = _bounded_pi(
                error_y, self.pitch_integral, dt, PITCH_FEEDBACK["proportional_gain"],
                PITCH_FEEDBACK["integral_gain_per_s"], PITCH_FEEDBACK["integral_limit_rad"],
                PITCH_FEEDBACK["correction_limit_rad"],
            )
            self.correction[4] = correction_y
            self.measurements["pitch_limit_steps"] += int(pitch_limited)
            self.measurements["peak_pitch_error_rad"] = max(self.measurements["peak_pitch_error_rad"], abs(error_y))
            self.measurements["peak_pitch_correction_rad"] = max(
                self.measurements["peak_pitch_correction_rad"], abs(float(correction_y)),
            )
            if self.roll_reference_rotation is not None:
                roll_angle, roll_axis = lab._axis_angle(self.roll_reference_rotation @ actual.T)
                error_x = float(roll_angle * roll_axis[0])
                correction_x, self.roll_integral, limited = _bounded_pi(
                    error_x, self.roll_integral, dt, SEAT_ROLL_FEEDBACK["proportional_gain"],
                    SEAT_ROLL_FEEDBACK["integral_gain_per_s"], SEAT_ROLL_FEEDBACK["integral_limit_rad"],
                    SEAT_ROLL_FEEDBACK["correction_limit_rad"],
                )
                self.correction[3] = correction_x
                self.roll_measurements["command_updates"] += 1
                self.roll_measurements["limit_steps"] += int(limited)
                self.roll_measurements["peak_error_rad"] = max(self.roll_measurements["peak_error_rad"], abs(error_x))
                self.roll_measurements["peak_correction_rad"] = max(
                    self.roll_measurements["peak_correction_rad"], abs(float(correction_x)),
                )

        logger.mj.mj_jacBody(
            logger.m, logger.d, self.jacobian[:3], self.jacobian[3:], logger.f.ee,
        )
        jacobian = self.jacobian[:, :6]
        correction = jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + self.regularizer, self.correction,
        )
        bound = XY_FEEDBACK["joint_correction_limit_rad"]
        nominal = np.clip(target, self.lower, self.upper)
        bounded_target = nominal + np.clip(correction, -bound, bound)
        commanded = np.clip(bounded_target, self.lower, self.upper)
        self.measurements["command_updates"] += 1
        self.measurements["xy_limit_steps"] += int(np.any(xy_limited))
        self.measurements["joint_limit_steps"] += int(
            np.any(np.abs(correction) > bound) or np.any(commanded != bounded_target),
        )
        self.measurements["peak_applied_joint_correction_rad"] = max(
            self.measurements["peak_applied_joint_correction_rad"],
            float(np.max(np.abs(commanded - nominal))),
        )
        return commanded


def _phase(logger, name, target, gripper, steps=3000, mode="settle", command_filter=None):
    return asdict(lab.drive(
        logger.m, logger.d, logger.mj, target, gripper, nominal_steps=steps,
        phase=name, mode=mode, logger=logger, cfg=lab.DriverConfig(timeout_factor=1),
        command_filter=command_filter,
    ))


def _vertical_move(logger, phase, waypoint, closed, anchor_xy, rotation, *,
                   stop_at_floor=False, command_filter=None):
    kin = lab.ArmKinematics(logger.m, logger.mj)
    target_pos, _ = kin.fk(waypoint)
    target_pos[:2] = anchor_xy
    targets, ik_positions = lab.cartesian_targets(
        logger.m, logger.mj, logger.d.qpos[:6].copy(), target_pos, rotation,
        duration_s=VERTICAL_DURATION_S, profile="minjerk",
    )
    recorded = []
    motion = lab.execute_targets(
        logger.m, logger.d, logger.mj, targets, closed, phase=phase, logger=logger,
        trace=recorded, stop_when=(lambda: logger.active_contacts()["floor"]) if stop_at_floor else None,
        command_filter=command_filter,
    )
    stopped = motion.reason == "stop_condition"
    hold_target = logger.d.qpos[:6].copy() if stopped else targets[-1]
    state = asdict(motion)
    state["name"] = phase + "_motion"
    state["requested_xyz_m"] = target_pos.tolist()
    state["floor_stop_triggered"] = stopped
    state["max_ik_xy_deviation_mm"] = 1000 * float(
        np.max(np.linalg.norm(ik_positions[:, :2] - anchor_xy, axis=1)),
    )
    state["max_sampled_xy_deviation_mm"] = 1000 * max(
        float(np.linalg.norm(np.asarray(row["ee_pos"][:2]) - anchor_xy))
        for row in recorded
    )
    return state, hold_target


def _continue_into_pocket(logger, result, closed, descent, verify_seat_steps, reference_x_shift_mm,
                          seat_roll_feedback):
    stages = result["stages"]
    c4 = result["c4"]
    if not all(c4.values()):
        return "c4_gate_blocked"
    if any("rim" in events for events in logger.contacts.values()):
        return "rim_before_pre_insertion"
    pre_target = SEAT_WAYPOINTS["pre_insert"]
    seat_target = SEAT_WAYPOINTS["insert"]
    feedback = None
    if descent != "nominal":
        anchor_xy = logger.d.xpos[logger.f.ee, :2].copy()
        if reference_x_shift_mm:
            anchor_xy[0] += reference_x_shift_mm / 1000
        rotation = logger.d.xmat[logger.f.ee].reshape(3, 3).copy()
        if descent in ("xy_feedback", "xy_pitch_feedback"):
            feedback = EndEffectorXYFeedback(
                logger, anchor_xy, reference_rotation=rotation if descent == "xy_pitch_feedback" else None,
            )
            result["xy_feedback"] = feedback.measurements
        motion, pre_target = _vertical_move(
            logger, "pre_insertion", pre_target, closed, anchor_xy, rotation,
            command_filter=feedback,
        )
        stages.append(motion)
    pre = _phase(logger, "pre_insertion", pre_target, closed, command_filter=feedback)
    stages.append(pre)
    if "rim" in logger.contacts.get("pre_insertion", {}):
        return "rim_during_pre_insertion"
    if not pre["converged"]:
        return "pre_insertion_timeout"

    if seat_roll_feedback:
        result["seat_roll_feedback"] = feedback.enable_seat_roll_feedback()
    floor_stop_triggered = False
    if descent != "nominal":
        motion, seat_target = _vertical_move(
            logger, "seating", seat_target, closed, anchor_xy, rotation,
            stop_at_floor=descent == "floor_stop", command_filter=feedback,
        )
        stages.append(motion)
        floor_stop_triggered = motion["floor_stop_triggered"]
    if not floor_stop_triggered:
        stages.append(_phase(logger, "seating", seat_target, closed, command_filter=feedback))
    stages.append(_phase(logger, "verify_seat", seat_target, closed, verify_seat_steps, "fixed",
                         command_filter=feedback))
    result["before_release"] = _seat_state(logger)
    if not result["before_release"]["floor_supported_and_aligned"]:
        return "seat_unverified"
    release_target = logger.d.ctrl[:6].copy() if feedback is not None else seat_target
    stages.append(_phase(logger, "release", release_target, lab.GRIPPER_OPEN, 500, "fixed"))
    stages.append(_phase(logger, "retreat", dtc.WAYPOINTS["retreat"], lab.GRIPPER_OPEN))
    result["after_retreat"] = _seat_state(logger)
    if result["after_retreat"]["floor_supported_and_aligned"]:
        return "seated_after_release"
    return "seat_lost_after_release"


def _run_case(args):
    (case, root, descent, trace_pocket, verify_seat_steps,
     reference_x_shift_mm, fixture_x_offset_mm, seat_roll_feedback) = args
    case_dir = root / "episodes" / case["id"]
    case_dir.mkdir(parents=True, exist_ok=False)
    trace = gzip.open(case_dir / TRACE_NAME, "xt", encoding="utf-8", newline="") if trace_pocket else nullcontext()
    with trace as stream:
        writer = None if stream is None else csv.writer(stream)
        if writer is not None:
            writer.writerow(TRACE_COLUMNS)
        result = _evaluate_case(
            case, case_dir, descent, writer, verify_seat_steps, reference_x_shift_mm, fixture_x_offset_mm,
            seat_roll_feedback,
        )
    _write(case_dir / "result.json", result)
    return result


def _evaluate_case(case, case_dir, descent, trace_writer, verify_seat_steps,
                   reference_x_shift_mm, fixture_x_offset_mm, seat_roll_feedback):
    spec = gsh_confirm2._spec(CANDIDATE, case["x_mm"], case["y_mm"], case["friction"])
    episode, logger = lab.run_episode(
        spec, case_dir, scene_loader=partial(measured_model, fixture_x_offset_mm=fixture_x_offset_mm),
        logger_type=partial(PocketLogger, trace_writer=trace_writer),
    )
    hold, transport = episode["hold"], episode["transport"]
    result = {
        "case": case,
        "model_sha256": _sha(Path(episode["scene"])),
        "c4": {
            "hold_grasp_contact": hold["grasp_present"],
            "hold_slip_at_most_0p5_mm": hold["slip_mm"] <= 0.5,
            "transport_drift_at_most_0p5_mm": transport["object_drift_mm"] <= 0.5,
            "level_d": transport["levels"]["D"],
            "converged": episode["all_phases_converged"],
        },
        "c4_measurements_mm": {
            "hold_slip": hold["slip_mm"],
            "relative_transport_drift": transport["object_drift_mm"],
            "transport_error": transport["error_mm"],
        },
        "stages": [],
    }
    result["outcome"] = _continue_into_pocket(
        logger, result, spec.close_cmd, descent, verify_seat_steps, reference_x_shift_mm, seat_roll_feedback,
    )
    result["pocket_contact_by_phase"] = logger.contacts
    result["terminal_state"] = _seat_state(logger)
    return result


def _validated_cases(rows):
    if not isinstance(rows, list):
        raise ValueError("cases must be a list")
    cases = []
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("each case must be an object")
        identifier = row.get("id")
        if not isinstance(identifier, str) or not re.fullmatch(r"B9-[0-9]+", identifier):
            raise ValueError("cases must have B9 case ids")
        case = {"id": identifier}
        for key in ("x_mm", "y_mm", "friction"):
            value = row.get(key)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"{identifier}: {key} must be a finite number")
            case[key] = value
        if case["friction"] < 0:
            raise ValueError(f"{identifier}: friction must be non-negative")
        cases.append(case)
    if not cases:
        raise ValueError("the source contains no cases to run")
    if len({row["id"] for row in cases}) != len(cases):
        raise ValueError("case ids must be unique")
    return cases


def _validate_pre_insertion_x_offset(value, descent):
    if type(value) not in (int, float) or not -MAX_PRE_INSERTION_X_OFFSET_MM <= value <= MAX_PRE_INSERTION_X_OFFSET_MM:
        raise ValueError(f"pre-insertion X offset must be within ±{MAX_PRE_INSERTION_X_OFFSET_MM:.2f} mm")
    if value and descent != "xy_pitch_feedback":
        raise ValueError("pre-insertion X offset requires xy_pitch_feedback")


def _validate_fixture_x_offset(value):
    if type(value) not in (int, float) or not -MAX_FIXTURE_X_OFFSET_MM <= value <= MAX_FIXTURE_X_OFFSET_MM:
        raise ValueError(f"fixture X offset must be within ±{MAX_FIXTURE_X_OFFSET_MM:.2f} mm")


def _reference_x_shift_mm(compensation, observation_bias, descent):
    if (type(observation_bias) not in (int, float)
            or not -MAX_PRE_INSERTION_X_OFFSET_MM <= observation_bias <= MAX_PRE_INSERTION_X_OFFSET_MM):
        raise ValueError(f"reference observation X bias must be within ±{MAX_PRE_INSERTION_X_OFFSET_MM:.2f} mm")
    if observation_bias and descent != "xy_pitch_feedback":
        raise ValueError("reference observation X bias requires xy_pitch_feedback")
    shift = compensation + observation_bias
    if abs(shift) > MAX_PRE_INSERTION_X_OFFSET_MM:
        raise ValueError(f"combined reference X shift must be within ±{MAX_PRE_INSERTION_X_OFFSET_MM:.2f} mm")
    return shift


def _freeze(args):
    source_path = args.case_grid or args.holdout
    source = json.loads(source_path.read_text(encoding="utf-8"))
    if args.case_grid:
        cases = _validated_cases(source["cases"])
        provenance = {"case_grid_sha256": _sha(source_path)}
    else:
        if source["summary"]["completed"] != source["summary"]["planned"]:
            raise ValueError("the source holdout must have a complete denominator")
        if any(row["status"] != "complete" for row in source["cases"]):
            raise ValueError("the source holdout contains an incomplete episode")
        cases = _validated_cases([row for row in source["cases"] if row["c5_prerequisites_1_through_4"]])
        provenance = {
            "holdout_report_sha256": _sha(source_path),
            "source_holdout_protocol_sha256": source["protocol_sha256"],
        }
    baseline_hash = None
    if args.baseline_c5:
        baseline = json.loads(args.baseline_c5.read_text(encoding="utf-8"))
        if [row["case"] for row in baseline["results"]] != cases:
            raise ValueError("the baseline C5 report must contain the same cases in order")
        baseline_hash = _sha(args.baseline_c5)
    protocol = {
        "candidate": CANDIDATE,
        "descent": args.descent,
        "verify_seat_steps": VERIFY_SEAT_STEPS if args.verify_seat_steps is None else args.verify_seat_steps,
        "pre_insertion_x_offset_mm": args.pre_insertion_x_offset_mm or 0.0,
        "reference_observation_x_bias_mm": args.reference_observation_x_bias_mm or 0.0,
        "fixture_x_offset_mm": args.fixture_x_offset_mm or 0.0,
        "pocket_trace": {"file": TRACE_NAME, "phases": TRACE_PHASES, "columns": TRACE_COLUMNS}
        if args.trace_pocket else None,
        "baseline_c5_report_sha256": baseline_hash,
        "xy_feedback": {
            **XY_FEEDBACK,
            "measurement": "simulated end-effector kinematics",
            "active_until": "end of seat verification",
        } if args.descent in ("xy_feedback", "xy_pitch_feedback") else None,
        "pitch_feedback": {
            **PITCH_FEEDBACK,
            "axis": "world Y component of the end-effector orientation error",
            "reference": "simulated end-effector orientation at end of C4",
        } if args.descent == "xy_pitch_feedback" else None,
        "seat_roll_feedback": SEAT_ROLL_FEEDBACK if args.seat_roll_feedback else None,
        "vertical_profile": {
            "duration_s_per_segment": VERTICAL_DURATION_S,
            "xy_and_orientation": "simulated end-effector pose at end of C4",
            "z": "nominal DTC-CRM waypoint height",
            "floor_stop": args.descent == "floor_stop",
            "floor_stop_hold": "current joint positions at the first active pocket-floor contact",
        } if args.descent != "nominal" else None,
        **provenance,
        "runner_sha256": _sha(Path(__file__)),
        "gsh_lab_sha256": _sha(Path(lab.__file__)),
        "measured_fixture_sha256": hashlib.sha256(dtc.PLATE_BLOCK.encode()).hexdigest(),
        "fixture": {
            "opening_mm": dtc.OPENING_MM,
            "floor_height_mm": dtc.POCKET_FLOOR * 1000,
            "depth_mm": 4.89,
            "plate_thickness_mm": 9.12,
            "assumed_outer_envelope_mm": [160, 125],
        },
        "waypoints": {**SEAT_WAYPOINTS, "retreat": dtc.WAYPOINTS["retreat"]},
        "decision": (
            "Recheck C4 in the measured pocket scene and require convergence. "
            "Advance past pre-insertion only after a rim-free approach. Release "
            "only after active floor support, depth error within 0.8 mm and lateral "
            "error within 0.4 mm. Repeat these measurements after release and retreat."
        ),
        "controls": {
            "centered_x_mm": 0.0,
            "offset_x_mm": 2.0,
            "metric": "first active pocket contact during a kinematic descent",
        },
        "cases": cases,
    }
    args.out.mkdir(parents=True, exist_ok=True)
    path = args.out / "c5-protocol.json"
    _write(path, protocol)
    print(_sha(path))


def _run(args):
    import mujoco

    protocol_path = args.out / "c5-protocol.json"
    if _sha(protocol_path) != args.protocol_sha256:
        raise ValueError("protocol digest mismatch")
    protocol = json.loads(protocol_path.read_text(encoding="utf-8"))
    if protocol["runner_sha256"] != _sha(Path(__file__)) or protocol["gsh_lab_sha256"] != _sha(Path(lab.__file__)):
        raise ValueError("runner or GSH harness changed after freezing")
    if protocol["measured_fixture_sha256"] != hashlib.sha256(dtc.PLATE_BLOCK.encode()).hexdigest():
        raise ValueError("measured fixture changed after freezing")
    descent = protocol.get("descent", "nominal")
    if descent not in DESCENTS:
        raise ValueError("unknown frozen descent mode")
    pre_insertion_x_offset_mm = protocol.get("pre_insertion_x_offset_mm", 0.0)
    _validate_pre_insertion_x_offset(pre_insertion_x_offset_mm, descent)
    reference_x_shift_mm = _reference_x_shift_mm(
        pre_insertion_x_offset_mm, protocol.get("reference_observation_x_bias_mm", 0.0), descent,
    )
    fixture_x_offset_mm = protocol.get("fixture_x_offset_mm", 0.0)
    _validate_fixture_x_offset(fixture_x_offset_mm)
    verify_seat_steps = protocol.get("verify_seat_steps", VERIFY_SEAT_STEPS)
    if type(verify_seat_steps) is not int or verify_seat_steps <= 0:
        raise ValueError("frozen verification duration must be a positive number of steps")
    if descent in ("xy_feedback", "xy_pitch_feedback") and any(
        protocol["xy_feedback"].get(key) != value for key, value in XY_FEEDBACK.items()
    ):
        raise ValueError("XY feedback gains or bounds changed after freezing")
    if descent == "xy_pitch_feedback" and any(
        protocol["pitch_feedback"].get(key) != value for key, value in PITCH_FEEDBACK.items()
    ):
        raise ValueError("pitch feedback gains or bounds changed after freezing")
    seat_roll_feedback = protocol.get("seat_roll_feedback")
    if seat_roll_feedback is not None and (descent != "xy_pitch_feedback" or seat_roll_feedback != SEAT_ROLL_FEEDBACK):
        raise ValueError("invalid frozen seating roll feedback")
    model, _ = measured_model(lab.SceneConfig(), args.out / "controls", fixture_x_offset_mm=fixture_x_offset_mm)
    controls = {
        "centered": _first_contact_control(model, mujoco, 0.0),
        "offset_2mm": _first_contact_control(model, mujoco, 2.0),
    }
    _write(args.out / "pocket-controls.json", controls)
    if controls["centered"]["active_contacts"] != {"floor": True, "rim": False}:
        raise ValueError("the centred pocket control must reach the floor first")
    if controls["offset_2mm"]["active_contacts"] != {"floor": False, "rim": True}:
        raise ValueError("the offset pocket control must reach the rim first")
    trace_pocket = protocol.get("pocket_trace") is not None
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = (
            (case, args.out, descent, trace_pocket, verify_seat_steps,
             reference_x_shift_mm, fixture_x_offset_mm, seat_roll_feedback is not None)
            for case in protocol["cases"]
        )
        results = list(pool.map(_run_case, jobs))
    summary = {
        "cases": len(results),
        "c4_requalified": sum(all(row["c4"].values()) for row in results),
        "seating_started": sum("before_release" in row for row in results),
        "outcome_counts": dict(Counter(row["outcome"] for row in results)),
    }
    _write(args.out / "c5-report.json", {
        "protocol_sha256": args.protocol_sha256,
        "descent": descent,
        "environment": lab.environment_manifest(),
        "summary": summary,
        "results": results,
    })
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--holdout", type=Path, help="Freeze eligible cases from this prior holdout report")
    action.add_argument("--case-grid", type=Path, help="Freeze every declared case from a JSON grid")
    action.add_argument("--protocol-sha256", help="Run the previously frozen protocol")
    parser.add_argument("--baseline-c5", type=Path, help="Record an existing paired C5 report when freezing")
    parser.add_argument("--descent", choices=DESCENTS, default="nominal", help="Descent mode to freeze")
    parser.add_argument("--seat-roll-feedback", action="store_true", help="Freeze world-X orientation feedback during seating")
    parser.add_argument("--verify-seat-steps", type=int, help="Freeze seat verification steps (default: 500)")
    parser.add_argument("--pre-insertion-x-offset-mm", type=float,
                        help="Freeze a signed world X shift of the XY+pitch descent reference in mm")
    parser.add_argument("--reference-observation-x-bias-mm", type=float,
                        help="Freeze a signed world X bias in the C4 arrival reference observation in mm")
    parser.add_argument("--fixture-x-offset-mm", type=float, help="Freeze a signed world X translation of the fixture in mm")
    parser.add_argument("--trace-pocket", action="store_true", help="Freeze per-step contact and pose traces")
    parser.add_argument("--out", type=Path, required=True, help="Local evidence directory")
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    if args.seat_roll_feedback:
        if args.protocol_sha256:
            parser.error("--seat-roll-feedback can only be set when freezing")
        if args.descent != "xy_pitch_feedback":
            parser.error("--seat-roll-feedback requires xy_pitch_feedback")
    if args.verify_seat_steps is not None:
        if args.protocol_sha256:
            parser.error("--verify-seat-steps can only be set when freezing")
        if args.verify_seat_steps <= 0:
            parser.error("--verify-seat-steps must be positive")
    if args.pre_insertion_x_offset_mm is not None:
        if args.protocol_sha256:
            parser.error("--pre-insertion-x-offset-mm can only be set when freezing")
        try:
            _validate_pre_insertion_x_offset(args.pre_insertion_x_offset_mm, args.descent)
        except ValueError as exc:
            parser.error(str(exc))
    if args.reference_observation_x_bias_mm is not None:
        if args.protocol_sha256:
            parser.error("--reference-observation-x-bias-mm can only be set when freezing")
        try:
            _reference_x_shift_mm(
                args.pre_insertion_x_offset_mm or 0.0, args.reference_observation_x_bias_mm, args.descent,
            )
        except ValueError as exc:
            parser.error(str(exc))
    if args.fixture_x_offset_mm is not None:
        if args.protocol_sha256:
            parser.error("--fixture-x-offset-mm can only be set when freezing")
        try:
            _validate_fixture_x_offset(args.fixture_x_offset_mm)
        except ValueError as exc:
            parser.error(str(exc))
    if args.protocol_sha256:
        _run(args)
    else:
        _freeze(args)


if __name__ == "__main__":
    main()
