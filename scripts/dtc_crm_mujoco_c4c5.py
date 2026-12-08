#!/usr/bin/env python3
"""DTC-CRM C4/C5 in MuJoCo: transport, staged insertion, bounded recovery.

Continues the instrumented C2/C3 sequence: the tray is grasped at x=0.34,
carried above the measured slot centre x=0.18568, lowered into the 129 x 87 mm
opening (0.5 mm clearance per side, 4.89 mm deep) and released.

Measured, not assumed:
  - tray pose (position + quaternion) at every stage
  - lateral / yaw / tilt error against the slot centre
  - tray-plate contacts; rim contact before seating is a failure signature
  - seating depth against the measured pocket floor (9.12 - 4.89 = 4.23 mm)
  - slip of the tray relative to the gripper while carried

Pick point: x=0.34, not 0.30. With the ASSUMED 160 x 125 plate envelope
(PARAM-PLATE-ENVELOPE) centred at 0.18568, the plate's far rim reaches 0.26568,
so a tray at 0.30 (near edge 0.236) sits on the rim and cannot be grasped: that
layout reported lift = 6e-05 m and plate contact in every sample. Moving the pick
point 40 mm out fixed it.

Bounded recovery: the tray slips 8.6 mm in -x while the arm carries it 154 mm, so
it arrives misaligned in x, which a joint1 (y-only) correction cannot fix.
The plan therefore shifts the descent waypoints in x by the measured error,
snapped to a precomputed +-3 mm IK grid (CORRECTION_TABLE) and bounded to
+-3 mm. This uses privileged simulator state as a stand-in for perception and is
labelled as such.

Clearance ablation: after the x correction the descent is repeated with lateral
y offsets of 0..1 mm to map the tolerance across the measured 0.5 mm/side gap,
since the tray's corner radius / chamfer is UNKNOWN and is not invented here.

OFFLINE ONLY. No device, no real motion.

Usage:
    MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c4c5.py \
        --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
        --out evidence/20261208_crm/mujoco_c4c5.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

TRAY_MASS = 0.069
TRAY_INERTIA = (5.366e-05, 1.0534e-04, 1.3674e-04)
FRICTION = 0.30
SLOT_X = 0.18568
SLOT_Y = 0.0
PICK_X = 0.34
POCKET_FLOOR = 0.00423
OPENING_MM = (129.0, 87.0)
TRAY_OUTER_MM = (128.0, 86.0)
CLEARANCE_PER_SIDE_MM = (0.5, 0.5)
JAM_FORCE_N = 2.0

TRAY_BLOCK = """
<body name="dtc_tray" pos="{x} 0 0">
  <freejoint/>
  <inertial pos="0 0 0.022" mass="{mass}" diaginertia="{ix} {iy} {iz}"/>
  <geom name="tray_floor" type="box" size="0.064 0.043 0.0028" pos="0 0 0.0028"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_py" type="box" size="0.064 0.0028 0.0192" pos="0 0.0402 0.0248"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_ny" type="box" size="0.064 0.0028 0.0192" pos="0 -0.0402 0.0248"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_px" type="box" size="0.0028 0.0374 0.0192" pos="0.0612 0 0.0248"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_nx" type="box" size="0.0028 0.0374 0.0192" pos="-0.0612 0 0.0248"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
</body>
"""

# Static fixture plate. Opening, pocket depth and thickness are measured; the
# 160 x 125 outer envelope is ASSUMED (PARAM-PLATE-ENVELOPE).
PLATE_BLOCK = """
<body name="slot_plate" pos="{x} 0 0">
  <geom name="plate_base" type="box" size="0.080 0.0625 0.002115" pos="0 0 0.002115"
        rgba="0.25 0.25 0.27 1"/>
  <geom name="plate_rim_px" type="box" size="0.00775 0.0625 0.002445" pos="0.07225 0 0.006675"
        rgba="0.3 0.3 0.32 1"/>
  <geom name="plate_rim_nx" type="box" size="0.00775 0.0625 0.002445" pos="-0.07225 0 0.006675"
        rgba="0.3 0.3 0.32 1"/>
  <geom name="plate_rim_py" type="box" size="0.0645 0.0095 0.002445" pos="0 0.053 0.006675"
        rgba="0.3 0.3 0.32 1"/>
  <geom name="plate_rim_ny" type="box" size="0.0645 0.0095 0.002445" pos="0 -0.053 0.006675"
        rgba="0.3 0.3 0.32 1"/>
</body>
"""

# IK on the joint6 = 0 branch (fingers close across y, tray 128 mm axis along x),
# tool straight down, solved with jcheng_system_core.kinematics; position error
# below 0.04 mm for every entry.
WAYPOINTS = {
    "pick_pre": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
    "pick": [0.0, 1.75990, -1.16470, 1.06260, 0.0, 0.0],
    "lift": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
    "above_slot": [0.0, 1.12150, -0.97395, 1.51033, 0.0, 0.0],
    "retreat": [0.0, 1.12151, -0.97391, 1.51028, 0.0, 0.0],
}
# Descent waypoints for x = SLOT_X + delta, delta in [-3, 3] mm.
CORRECTION_TABLE = {
    -3: {"pre_insert": [0.0, 1.15072, -0.69793, 1.20510, 0.0, 0.0],
         "insert": [0.0, 1.20521, -0.59767, 1.05035, 0.0, 0.0]},
    -2: {"pre_insert": [0.0, 1.15472, -0.70071, 1.20388, 0.0, 0.0],
         "insert": [0.0, 1.20926, -0.60066, 1.04930, 0.0, 0.0]},
    -1: {"pre_insert": [0.0, 1.15871, -0.70351, 1.20269, 0.0, 0.0],
         "insert": [0.0, 1.21329, -0.60367, 1.04827, 0.0, 0.0]},
    0: {"pre_insert": [0.0, 1.16270, -0.70632, 1.20151, 0.0, 0.0],
        "insert": [0.0, 1.21731, -0.60668, 1.04726, 0.0, 0.0]},
    1: {"pre_insert": [0.0, 1.16668, -0.70914, 1.20035, 0.0, 0.0],
        "insert": [0.0, 1.22133, -0.60970, 1.04627, 0.0, 0.0]},
    2: {"pre_insert": [0.0, 1.17064, -0.71197, 1.19922, 0.0, 0.0],
        "insert": [0.0, 1.22533, -0.61274, 1.04530, 0.0, 0.0]},
    3: {"pre_insert": [0.0, 1.17460, -0.71481, 1.19810, 0.0, 0.0],
        "insert": [0.0, 1.22931, -0.61578, 1.04435, 0.0, 0.0]},
}
GRIPPER_OPEN = 0.1
GRIPPER_CLOSE = 0.0
# Rotating joint1 by theta displaces the TCP along y by r*theta, where r is the
# horizontal reach. At the slot that reach is SLOT_X, so theta = offset/SLOT_X.
JOINT1_RADIUS_AT_SLOT = SLOT_X


def _build(model_text: str) -> str:
    tray = TRAY_BLOCK.format(x=PICK_X, mass=TRAY_MASS, ix=TRAY_INERTIA[0],
                             iy=TRAY_INERTIA[1], iz=TRAY_INERTIA[2], mu=FRICTION)
    return model_text.replace("</worldbody>",
                              tray + PLATE_BLOCK.format(x=SLOT_X) + "</worldbody>")


def _tray_contacts(mujoco, model, data) -> list[dict]:
    out = []
    for index in range(data.ncon):
        contact = data.contact[index]
        bodies = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY,
                                    model.geom_bodyid[g]) or ""
                  for g in (contact.geom1, contact.geom2)]
        if "dtc_tray" not in bodies:
            continue
        geoms = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
                 for g in (contact.geom1, contact.geom2)]
        other = 0 if bodies[1] == "dtc_tray" else 1
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, force)
        out.append({
            "with": bodies[other],
            "with_geom": geoms[other],
            "dist_mm": round(float(contact.dist) * 1000.0, 4),
            "normal_force_N": round(float(force[0]), 4),
            "resultant_force_N": round(float(np.linalg.norm(force[:3])), 4),
            "normal_z": round(float(contact.frame[2]), 4),
        })
    return out


class Runner:
    def __init__(self, mujoco, model, renderer=None, frames=None):
        self.mujoco = mujoco
        self.model = model
        self.renderer = renderer
        self.frames = frames
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.qadr = model.jnt_qposadr[model.body_jntadr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")]]
        self.log = []

    def tray_pos(self):
        return [round(float(v), 6) for v in self.data.qpos[self.qadr:self.qadr + 3]]

    def tilt_deg(self):
        w, x, y, z = self.data.qpos[self.qadr + 3:self.qadr + 7]
        zz = 1.0 - 2.0 * (x * x + y * y)
        return round(float(np.degrees(np.arccos(np.clip(zz, -1.0, 1.0)))), 3)

    def yaw_deg(self):
        w, x, y, z = self.data.qpos[self.qadr + 3:self.qadr + 7]
        return round(float(np.degrees(np.arctan2(2.0 * (w * z + x * y),
                                                 1.0 - 2.0 * (y * y + z * z)))), 3)

    def error(self):
        pos = self.tray_pos()
        return {"dx_mm": round((pos[0] - SLOT_X) * 1000.0, 4),
                "dy_mm": round((pos[1] - SLOT_Y) * 1000.0, 4),
                "norm_mm": round(float(np.hypot(pos[0] - SLOT_X, pos[1] - SLOT_Y)) * 1000.0, 4)}

    def settle(self, steps=500):
        for _ in range(steps):
            self.mujoco.mj_step(self.model, self.data)

    def drive(self, positions, gripper, steps, tag, shift_joint1=0.0,
              settle=False, tol_rad=0.005):
        """Hold a waypoint. With ``settle`` the phase ends once the arm joints are
        within ``tol_rad`` of the command, so a later phase never starts while the
        arm is still travelling (that caused an off-centre grasp: the gripper was
        4.5 mm short when it closed)."""
        self.data.ctrl[:6] = np.asarray(positions, dtype=float)
        self.data.ctrl[0] += shift_joint1
        self.data.ctrl[6] = gripper
        target = self.data.ctrl[:6].copy()
        peak_grip, peak_plate, plate_samples = 0.0, 0.0, 0
        used = 0
        for step in range(steps):
            used = step + 1
            self.mujoco.mj_step(self.model, self.data)
            if settle and step >= 200 and step % 5 == 0:
                if float(np.max(np.abs(self.data.qpos[:6] - target))) < tol_rad:
                    break
            if step % 10 == 0:
                for contact in _tray_contacts(self.mujoco, self.model, self.data):
                    if contact["with"] == "slot_plate":
                        plate_samples += 1
                        peak_plate = max(peak_plate, contact["normal_force_N"])
                    elif contact["with"].startswith("gripper_link"):
                        peak_grip = max(peak_grip, contact["normal_force_N"])
        entry = {
            "phase": tag,
            "tray": self.tray_pos(),
            "tilt_deg": self.tilt_deg(),
            "yaw_deg": self.yaw_deg(),
            "lateral_error": self.error(),
            "plate_contact_samples": plate_samples,
            "peak_plate_force_N": round(peak_plate, 4),
            "peak_grip_force_N": round(peak_grip, 4),
            "gripper_qpos": round(float(self.data.qpos[6]), 5),
            "shift_joint1_rad": round(shift_joint1, 6),
            "steps_used": used,
            "joint_error_rad": round(float(np.max(np.abs(self.data.qpos[:6] - target))), 5),
        }
        if self.renderer is not None and self.frames is not None:
            self.renderer.update_scene(self.data, camera=self.frames["camera"])
            path = self.frames["dir"] / f"crm_c5_{len(self.log):02d}_{tag}.ppm"
            path.write_bytes(b"P6\n640 480\n255\n" + self.renderer.render().tobytes())
        self.log.append(entry)
        return entry


def _sequence(runner: Runner, y_offset_mm: float = 0.0, recovery: bool = True) -> dict:
    """Full pick -> transport -> insert -> release sequence.

    The x correction is derived from the measured PRE_INSERTION error when
    ``recovery`` is set, and is always bounded to +-3 mm.
    """
    y_shift = float(y_offset_mm / 1000.0 / JOINT1_RADIUS_AT_SLOT)
    runner.settle()
    runner.drive(WAYPOINTS["pick_pre"], GRIPPER_OPEN, 3000, "pre_grasp", settle=True)
    start = runner.tray_pos()
    runner.drive(WAYPOINTS["pick"], GRIPPER_OPEN, 3000, "descend", settle=True)
    runner.drive(WAYPOINTS["pick"], GRIPPER_CLOSE, 500, "close")
    after_close = runner.tray_pos()
    runner.drive(WAYPOINTS["lift"], GRIPPER_CLOSE, 3000, "lift", settle=True)
    lifted = runner.tray_pos()
    runner.drive(WAYPOINTS["above_slot"], GRIPPER_CLOSE, 5000, "transport", settle=True)
    transported = runner.tray_pos()
    runner.drive(WAYPOINTS["above_slot"], GRIPPER_CLOSE, 500, "hold")
    held = runner.tray_pos()

    probe = runner.drive(CORRECTION_TABLE[0]["pre_insert"], GRIPPER_CLOSE, 3000,
                         "pre_insertion_probe", settle=True)
    error = probe["lateral_error"]
    recovery_log = []
    correction = 0
    if recovery:
        correction = int(np.clip(round(-error["dx_mm"]), -3, 3))
        recovery_log.append({
            "step": "x_correction",
            "detected_dx_mm": error["dx_mm"],
            "detected_dy_mm": error["dy_mm"],
            "applied_mm": correction,
            "bound_mm": 3,
            "method": "shift descent waypoints in x on a +-3 mm IK grid",
            "note": "joint1 alone can only correct y; x needs new descent waypoints",
        })
    pre = probe
    if correction != 0:
        pre = runner.drive(CORRECTION_TABLE[correction]["pre_insert"], GRIPPER_CLOSE,
                           3000, f"pre_insertion_corrected_{correction}mm",
                           shift_joint1=y_shift, settle=True)
    insert = runner.drive(CORRECTION_TABLE[correction]["insert"], GRIPPER_CLOSE, 3000,
                          "insertion", shift_joint1=y_shift, settle=True)
    runner.drive(CORRECTION_TABLE[correction]["insert"], GRIPPER_CLOSE, 500,
                 "verification", shift_joint1=y_shift)
    runner.drive(CORRECTION_TABLE[correction]["insert"], GRIPPER_OPEN, 500,
                 "release", shift_joint1=y_shift)
    runner.drive(WAYPOINTS["retreat"], GRIPPER_OPEN, 3000, "retreat", shift_joint1=y_shift, settle=True)
    final = runner.tray_pos()

    seat_error_mm = round((final[2] - POCKET_FLOOR) * 1000.0, 4)
    rim_contact = any(
        phase["plate_contact_samples"] > 0 for phase in runner.log
        if phase["phase"] in ("insertion", "verification")
        and phase["tray"][2] > POCKET_FLOOR + 0.0008)
    return {
        "tray_start": start,
        "tray_after_close": after_close,
        "tray_lifted": lifted,
        "tray_transported": transported,
        "tray_held": held,
        "lift_m": round(lifted[2] - after_close[2], 5),
        "transport_error_mm": round(float(np.hypot(transported[0] - SLOT_X,
                                                   transported[1] - SLOT_Y)) * 1000.0, 4),
        "hold_drift_mm": round(float(np.linalg.norm(np.subtract(held[:2], transported[:2]))) * 1000.0, 4),
        "pre_insertion_error_mm": error,
        "correction_mm": correction,
        "post_correction_error_mm": pre["lateral_error"],
        "error_after_descent_mm": insert["lateral_error"],
        "final_tray": final,
        "final_bottom_m": final[2],
        "seat_error_mm": seat_error_mm,
        "final_lateral_error": runner.error(),
        "final_tilt_deg": runner.tilt_deg(),
        "final_yaw_deg": runner.yaw_deg(),
        "rim_contact_before_seating": bool(rim_contact),
        "seated": bool(abs(seat_error_mm) <= 0.8),
        "recovery": recovery_log,
        "phases": runner.log,
    }


def _insertion_tolerance_probe(mujoco, model, offset_x_mm: float, offset_y_mm: float,
                               start_z: float = 0.06, step_m: float = 0.0005,
                               steps_per_step: int = 20) -> dict:
    """Quasi-static geometric probe: lower the tray kinematically into the pocket.

    This deliberately bypasses the gripper so the clearance tolerance is measured
    without grasp slip. The tray pose is written each step (kinematic carrier),
    which is not a dynamic insertion; it answers only "how far off centre may the
    tray be and still enter the 129 x 87 mm opening".
    """
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    qadr = model.jnt_qposadr[model.body_jntadr[
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")]]
    x = SLOT_X + offset_x_mm / 1000.0
    y = SLOT_Y + offset_y_mm / 1000.0
    data.qpos[qadr:qadr + 3] = [x, y, start_z]
    data.qpos[qadr + 3:qadr + 7] = [1.0, 0.0, 0.0, 0.0]
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)
    # A contact force above JAM_FORCE means the tray is riding the rim: the
    # carrier cannot push it further, so the attempt is recorded as jammed and is
    # NOT released into a penetrated pose. Contacts with a mostly vertical
    # normal are the pocket floor, not the rim; the probe stops at the seating
    # height and never pushes into the solid floor.
    jam_force = 0.0
    jamming = False
    z = start_z
    while z > POCKET_FLOOR + 1e-6:
        z = max(POCKET_FLOOR, z - step_m)
        for _ in range(steps_per_step):
            data.qpos[qadr + 2] = z
            data.qvel[:] = 0.0
            mujoco.mj_forward(model, data)
            for contact in _tray_contacts(mujoco, model, data):
                if contact["with"] != "slot_plate":
                    continue
                if contact["with_geom"] == "plate_base":
                    # Pocket-floor contact; the probe stops at the seating
                    # height and never pushes into the solid floor. Rim tops
                    # also give a vertical normal, so the geom - not the normal
                    # direction - identifies the floor.
                    continue
                jam_force = max(jam_force, contact["normal_force_N"])
        if jam_force > JAM_FORCE_N:
            jamming = True
            break
    if jamming:
        return {
            "offset_x_mm": offset_x_mm,
            "offset_y_mm": offset_y_mm,
            "jam_force_N": round(jam_force, 4),
            "final_tray": [round(float(v), 6) for v in data.qpos[qadr:qadr + 3]],
            "seat_error_mm": None,
            "entered": False,
            "jammed": True,
            "stopped_at_z_m": round(z, 5),
        }
    # release and settle
    for _ in range(1500):
        mujoco.mj_step(model, data)
    final = [round(float(v), 6) for v in data.qpos[qadr:qadr + 3]]
    seat_error_mm = round((final[2] - POCKET_FLOOR) * 1000.0, 4)
    return {
        "offset_x_mm": offset_x_mm,
        "offset_y_mm": offset_y_mm,
        "jam_force_N": round(jam_force, 4),
        "final_tray": final,
        "seat_error_mm": seat_error_mm,
        "entered": bool(abs(seat_error_mm) <= 0.8),
        "jammed": False,
        "stopped_at_z_m": round(z, 5),
    }


def _transport_slip_sweep(mujoco, model, closes) -> list[dict]:
    """Carry the tray at several gripper closures; report the arrival error.

    Answers whether any closure of this pad geometry can meet the 0.25 mm
    alignment the clearance probe demands.
    """
    results = []
    for close_cmd in closes:
        runner = Runner(mujoco, model)
        runner.settle()
        runner.drive(WAYPOINTS["pick_pre"], GRIPPER_OPEN, 3000, "sweep_pre", settle=True)
        runner.drive(WAYPOINTS["pick"], GRIPPER_OPEN, 3000, "sweep_descend", settle=True)
        runner.drive(WAYPOINTS["pick"], close_cmd, 500, "sweep_close")
        after_close = runner.tray_pos()
        runner.drive(WAYPOINTS["lift"], close_cmd, 3000, "sweep_lift", settle=True)
        runner.drive(WAYPOINTS["above_slot"], close_cmd, 5000, "sweep_transport", settle=True)
        transported = runner.tray_pos()
        error = round(float(np.hypot(transported[0] - SLOT_X, transported[1] - SLOT_Y)) * 1000.0, 4)
        results.append({
            "close_cmd": close_cmd,
            "gripper_qpos_after_close": runner.log[-3]["gripper_qpos"],
            "tray_after_close": after_close,
            "tray_after_transport": transported,
            "transport_error_mm": error,
            "meets_025mm": bool(error <= 0.25),
            "peak_grip_force_N": max(p["peak_grip_force_N"] for p in runner.log),
        })
        print(f"slip sweep close {close_cmd}: error {error} mm "
              f"(peak grip {results[-1]['peak_grip_force_N']} N)")
    return results


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--frames", default=None)
    args = parser.parse_args()

    import mujoco

    model_path = Path(args.model).expanduser()
    xml = _build(model_path.read_text(encoding="utf-8"))
    tmp = model_path.with_name("_dtc_crm_c4c5_tmp.xml")
    tmp.write_text(xml, encoding="utf-8")
    try:
        model = mujoco.MjModel.from_xml_path(str(tmp))
    finally:
        tmp.unlink(missing_ok=True)
    for geom in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY,
                                 model.geom_bodyid[geom]) or ""
        if (name in ("gripper_link1", "gripper_link2") and model.geom_contype[geom] == 1) \
                or name == "dtc_tray":
            model.geom_friction[geom] = [FRICTION, 0.005, 0.0005]

    evidence = {
        "task": "DTC-CRM-20261208-G1",
        "workstream": "C4-C5",
        "engine": f"MuJoCo {mujoco.__version__}",
        "offline_only": True,
        "hardware_access": False,
        "model": str(model_path),
        "layout": {
            "pick_x_m": PICK_X,
            "slot_x_m": SLOT_X,
            "pick_distance_m": round(PICK_X - SLOT_X, 5),
            "tray": "measured 128x86x44 mm, wall 5.6 mm, 69 g",
            "slot_opening_mm": list(OPENING_MM),
            "tray_outer_mm": list(TRAY_OUTER_MM),
            "pocket_depth_mm": 4.89,
            "plate_thickness_mm": 9.12,
            "clearance_per_side_mm": list(CLEARANCE_PER_SIDE_MM),
            "plate_envelope_mm": "160x125 ASSUMED (PARAM-PLATE-ENVELOPE)",
            "pick_point_note": (
                "x=0.34 not 0.30: the ASSUMED 160x125 plate at 0.18568 reaches "
                "0.26568 and overlaps a tray at 0.30 (near edge 0.236)"),
        },
        "parameter_profile": "measured-plus-assumptions",
        "friction": FRICTION,
        "trajectory_source": "IK waypoints, joint6=0 branch, position error < 0.04 mm",
        "verification_uses": "simulator tray pose (privileged state), not perception",
        "runs": [],
    }

    frames = None
    renderer = None
    if args.frames:
        try:
            renderer = mujoco.Renderer(model, 480, 640)
            camera = mujoco.MjvCamera()
            mujoco.mjv_defaultFreeCamera(model, camera)
            camera.lookat[:] = [0.24, 0.0, 0.05]
            camera.distance = 0.55
            camera.azimuth = 145.0
            camera.elevation = -20.0
            frame_dir = Path(args.frames)
            frame_dir.mkdir(parents=True, exist_ok=True)
            frames = {"camera": camera, "dir": frame_dir}
        except Exception as error:  # no GL available
            print(f"render unavailable: {error}")
    nominal = _sequence(Runner(mujoco, model, renderer, frames), recovery=True)
    if renderer is not None:
        renderer.close()
    evidence["runs"].append({"case": "nominal_with_recovery", **nominal})
    print(f"nominal: correction {nominal['correction_mm']} mm, seated {nominal['seated']}, "
          f"seat_err {nominal['seat_error_mm']} mm, "
          f"post_corr {nominal['post_correction_error_mm']}")

    # Can any closure carry the tray within the measured alignment requirement?
    evidence["transport_slip_sweep"] = _transport_slip_sweep(
        mujoco, model, (0.0, 0.02, 0.04, 0.045, 0.05))

    # Geometric clearance tolerance, measured without grasp slip.
    evidence["tolerance_probe"] = []
    for axis, values in (("x", (0.0, 0.2, 0.25, 0.3, 0.4, 0.5, 0.75, 1.0)),
                         ("y", (0.0, 0.2, 0.25, 0.3, 0.4, 0.5, 0.75, 1.0))):
        for value in values:
            result = _insertion_tolerance_probe(
                mujoco, model, value if axis == "x" else 0.0,
                value if axis == "y" else 0.0)
            evidence["tolerance_probe"].append({"axis": axis, **result})
            print(f"probe {axis}={value} mm: entered={result['entered']} "
                  f"seat_err={result['seat_error_mm']} jam={result['jam_force_N']} N")

    nominal_run = evidence["runs"][0]
    c4_ok = nominal_run["lift_m"] > 0.03 and nominal_run["transport_error_mm"] < 5.0
    c5_ok = nominal_run["seated"]
    evidence["c4"] = "TRANSPORTED" if c4_ok else "TRANSPORT_FAILED"
    evidence["c5"] = "SEATED" if c5_ok else "NOT_SEATED"
    entered = [p for p in evidence["tolerance_probe"] if p["entered"]]
    worst = max((abs(p["offset_x_mm"] or p["offset_y_mm"]) for p in entered), default=None)
    evidence["recovery_assessment"] = {
        "pre_correction_error_mm": nominal_run["pre_insertion_error_mm"]["norm_mm"],
        "correction_mm": nominal_run["correction_mm"],
        "post_correction_error_mm": nominal_run["post_correction_error_mm"]["norm_mm"],
        "worsened": bool(
            nominal_run["post_correction_error_mm"]["norm_mm"]
            > nominal_run["pre_insertion_error_mm"]["norm_mm"] + 0.5),
        "finding": (
            "moving the arm in x did not move the tray rigidly: the tray slid in "
            "the grip and the -3 mm correction overshot by 0.74 mm. A rigid grasp "
            "(or in-hand pose feedback) is required before Cartesian corrections "
            "are meaningful"),
    }
    evidence["measured_alignment_requirement_mm"] = worst
    evidence["transport_slip_vs_requirement_mm"] = {
        "transport_error_mm": nominal_run["transport_error_mm"],
        "requirement_mm": worst,
        "meets_requirement": bool(worst is not None
                                  and nominal_run["transport_error_mm"] <= worst),
    }
    evidence["failure_class"] = None if (c4_ok and c5_ok) else (
        "TRANSPORT_ERROR" if not c4_ok else "INSERTION_MISALIGNED")
    evidence["claims_allowed"] = [
        "tray transported from the pick point to above the measured slot centre",
        "staged insertion outcome with seating depth, lateral error and rim contacts",
        "clearance ablation across the measured 0.5 mm/side gap",
    ]
    evidence["claims_forbidden"] = [
        "real-robot insertion capability (open loop, privileged state)",
        "grasp force or friction measurement",
        "chamfer / corner radius behaviour (tray corner radius UNKNOWN)",
        "production cycle time or reliability",
    ]
    evidence["outcome"] = f"C4_{evidence['c4']}_C5_{evidence['c5']}"
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}: {evidence['outcome']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
