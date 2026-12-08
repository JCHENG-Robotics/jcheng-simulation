#!/usr/bin/env python3
"""DTC-CRM C2/C3 in MuJoCo: instrumented gripper contact, grasp, lift, release.

Why MuJoCo: the Gazebo Sim 8.15 build in this workspace does not publish the
`/world/<name>/contacts` topic (no publisher even in a minimal dartsim world),
so event-level contact evidence (pairs, normal force, penetration) is recorded
here from `MjData.contact` / `mj_contactForce`, which exposes it natively.

The tray is injected into the existing piper_x_gripper model as a free body with
the MEASURED geometry (128 x 86 x 44 mm, 5.6 mm walls, 69 g) and its measured
mass. Nothing about the robot is re-authored: the arm, gripper and its equality
couplings come from the checked-in model.

Grasp geometry (measured, not tuned to look good): the gripper pads close along
y, so the 86 mm walls are pinched. The tray's 128 mm axis stays along x.

Friction is swept over the profile values (0.20 / 0.30 / 0.40). MuJoCo combines
friction by geom priority and otherwise takes the element-wise max, so the sweep
sets BOTH the finger-pad and tray geoms; otherwise the pad value (1.0) would
mask the tray value and the sweep would be meaningless.

OFFLINE ONLY. No device, no real motion, no network.

Usage (on the workstation that holds the model):
    MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c2c3.py \
        --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
        --out evidence/20261208_crm/mujoco_c2c3.json --frames docs/figures
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

TRAY_MASS = 0.069
TRAY_INERTIA = (5.366e-05, 1.0534e-04, 1.3674e-04)
TRAY_TEMPLATE = """
<body name="dtc_tray" pos="0.34 0 0">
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

# IK solutions for the tray at (0.30, 0, z) with the tool straight down and
# joint6 = 0 so the fingers close across y. Computed with
# jcheng_system_core.kinematics (tool_from_offset 0.15).
WAYPOINTS = {
    "pre_grasp": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
    "grasp": [0.0, 1.75990, -1.16470, 1.06260, 0.0, 0.0],
    "lift": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
}
GRIPPER_OPEN = 0.1
# Fully closed is the hardware command. The measured finger stroke is still an
# open parameter (PARAM-GRIP-STROKE), so the commanded closure is reported, not
# assumed to be a calibrated grip force.
GRIPPER_CLOSE = 0.0


def _build_xml(model_text: str, mu: float) -> str:
    tray = TRAY_TEMPLATE.format(mass=TRAY_MASS, ix=TRAY_INERTIA[0], iy=TRAY_INERTIA[1],
                                iz=TRAY_INERTIA[2], mu=mu)
    return model_text.replace("</worldbody>", tray + "</worldbody>")


def _contact_pairs(mujoco, model, data) -> list[dict]:
    pairs = []
    for index in range(data.ncon):
        contact = data.contact[index]
        body1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[contact.geom1])
        body2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, model.geom_bodyid[contact.geom2])
        if body1 is None or body2 is None:
            continue
        finger = [b for b in (body1, body2) if b.startswith("gripper_link")]
        other = [b for b in (body1, body2) if b == "dtc_tray"]
        if not finger or not other:
            continue
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, index, force)
        pairs.append({
            "finger_body": finger[0],
            "dist_mm": round(float(contact.dist) * 1000.0, 4),
            "normal_force_N": round(float(force[0]), 4),
            "resultant_force_N": round(float(np.linalg.norm(force[:3])), 4),
        })
    return pairs


def _run_trial(
    mujoco,
    model,
    friction: float,
    close_cmd: float,
    record=None,
    render=None,
) -> dict:
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    tray_qpos = model.jnt_qposadr[model.body_jntadr[
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")]]

    def tray():
        return [round(float(v), 5) for v in data.qpos[tray_qpos:tray_qpos + 3]]

    def drive(positions, gripper, steps, phase, settle=False, tol_rad=0.005):
        data.ctrl[:6] = np.asarray(positions, dtype=float)
        data.ctrl[6] = gripper
        target = data.ctrl[:6].copy()
        peak, pairs, penetrations = 0.0, [], []
        for step in range(steps):
            mujoco.mj_step(model, data)
            if settle and step >= 200 and step % 5 == 0:
                if float(np.max(np.abs(data.qpos[:6] - target))) < tol_rad:
                    break
            if step % 10 == 0:
                found = _contact_pairs(mujoco, model, data)
                if found:
                    pairs.append(len(found))
                    peak = max(peak, max(p["normal_force_N"] for p in found))
                    penetrations.extend(p["dist_mm"] for p in found)
            if record is not None:
                record.append({"phase": phase, "step": step, "tray": tray(),
                               "n_contacts": len(_contact_pairs(mujoco, model, data))})
        return {
            "phase": phase,
            "samples_with_contact": len(pairs),
            "max_pairs": max(pairs, default=0),
            "peak_normal_force_N": round(peak, 4),
            "max_penetration_mm": round(min(penetrations), 4) if penetrations else None,
            "tray": tray(),
            "gripper_qpos": round(float(data.qpos[6]), 5),
        }

    for _ in range(500):
        mujoco.mj_step(model, data)  # settle, nothing commanded
    if render is not None:
        render(data, "00_start")

    log = []
    phases = []
    phases.append(drive(WAYPOINTS["pre_grasp"], GRIPPER_OPEN, 3000, "pre_grasp", settle=True))
    if render is not None:
        render(data, "01_pre_grasp")
    phases.append(drive(WAYPOINTS["grasp"], GRIPPER_OPEN, 3000, "descend", settle=True))
    if render is not None:
        render(data, "02_grasp_pose")
    at_close = tray()
    phases.append(drive(WAYPOINTS["grasp"], close_cmd, 500, "close"))
    if render is not None:
        render(data, "03_closed")
    after_close = tray()
    phases.append(drive(WAYPOINTS["lift"], close_cmd, 3000, "lift", settle=True))
    if render is not None:
        render(data, "04_lifted")
    after_lift = tray()
    hold_start = tray()
    phases.append(drive(WAYPOINTS["lift"], close_cmd, 500, "hold"))
    hold_end = tray()
    phases.append(drive(WAYPOINTS["lift"], GRIPPER_OPEN, 500, "release"))
    if render is not None:
        render(data, "05_released")
    after_release = tray()

    lift = round(after_lift[2] - after_close[2], 5)
    hold_slip = round(float(np.linalg.norm(np.subtract(hold_end[:2], hold_start[:2]))), 5)
    hold_drop = round(hold_end[2] - hold_start[2], 5)
    return {
        "friction": friction,
        "close_cmd": close_cmd,
        "tray_at_close": at_close,
        "tray_after_close": after_close,
        "tray_after_lift": after_lift,
        "tray_hold_start": hold_start,
        "tray_hold_end": hold_end,
        "tray_after_release": after_release,
        "lift_m": lift,
        "hold_slip_m": hold_slip,
        "hold_drop_m": hold_drop,
        "contact_on_close": max(p["samples_with_contact"] for p in phases if p["phase"] == "close"),
        "max_pairs_close": max((p["max_pairs"] for p in phases if p["phase"] == "close"), default=0),
        "peak_force_close_N": max((p["peak_normal_force_N"] for p in phases
                                   if p["phase"] == "close"), default=0.0),
        "peak_force_lift_N": max((p["peak_normal_force_N"] for p in phases
                                  if p["phase"] == "lift"), default=0.0),
        "max_penetration_close_mm": min((p["max_penetration_mm"] for p in phases
                                         if p["phase"] == "close"), default=None),
        "max_penetration_lift_mm": min((p["max_penetration_mm"] for p in phases
                                        if p["phase"] == "lift"), default=None),
        "gripper_qpos_after_close": max((p["gripper_qpos"] for p in phases
                                         if p["phase"] == "close"), default=None),
    }


def _classify(trial: dict) -> dict:
    contact = trial["max_pairs_close"] > 0
    lifted = trial["lift_m"] > 0.03
    held = lifted and trial["hold_slip_m"] < 0.01 and trial["hold_drop_m"] > -0.01
    released = trial["tray_after_release"][2] < 0.02
    if not contact:
        outcome = "NO_CONTACT"
    elif not lifted:
        outcome = "CONTACT_NO_LIFT"
    elif not held:
        outcome = "LIFT_UNSTABLE"
    else:
        outcome = "LIFTED"
    failure = None
    if outcome == "NO_CONTACT":
        failure = "GRASP_GEOMETRY_MISS"
    elif outcome == "CONTACT_NO_LIFT":
        failure = "INSUFFICIENT_GRIP_FORCE"
    elif outcome == "LIFT_UNSTABLE":
        failure = "SLIP_DURING_HOLD"
    return {
        "c2": "CONTACT_DETECTED" if contact else "NO_CONTACT",
        "c3": outcome,
        "c3_release_reset": bool(released),
        "failure_class": failure,
    }


def _render_frames(mujoco, model, out_dir: Path, friction: float, close_cmd: float) -> list[str]:
    frames: list[str] = []
    try:
        renderer = mujoco.Renderer(model, 480, 640)
    except Exception as error:  # headless / no GL
        return [f"RENDER_UNAVAILABLE: {error}"]
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultFreeCamera(model, camera)
    camera.lookat[:] = [0.26, 0.0, 0.06]
    camera.distance = 0.55
    camera.azimuth = 145.0
    camera.elevation = -22.0

    def render(data, tag):
        renderer.update_scene(data, camera=camera)
        path = out_dir / f"crm_c2c3_{tag}.ppm"
        path.write_bytes(b"P6\n640 480\n255\n" + renderer.render().tobytes())
        frames.append(str(path))

    # Render the same run that produced the C2/C3 measurements, so the frames
    # and the evidence tables describe one sequence rather than two.
    _run_trial(mujoco, model, friction, close_cmd, render=render)
    renderer.close()
    return frames


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--frames", default=None)
    parser.add_argument("--frictions", default="0.20,0.30,0.40")
    parser.add_argument("--closes", default="0.0,0.04")
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()

    import mujoco

    model_path = Path(args.model).expanduser()
    model_text = model_path.read_text(encoding="utf-8")
    frictions = [float(v) for v in args.frictions.split(",")]
    closes = [float(v) for v in args.closes.split(",")]

    evidence = {
        "task": "DTC-CRM-20261208-G1",
        "workstream": "C2-C3",
        "engine": f"MuJoCo {mujoco.__version__}",
        "offline_only": True,
        "hardware_access": False,
        "model": str(model_path),
        "tray_model": "measured 128x86x44 mm, wall 5.6 mm, 69 g (injected free body)",
        "parameter_profile": "measured-plus-assumptions",
        "friction_semantics": (
            "friction swept on BOTH finger pads and tray geoms; MuJoCo otherwise "
            "combines friction by max, which would hide the tray value"
        ),
        "grasp_axis": "y (joint6 = 0); tray 128 mm axis along x",
        "close_semantics": (
            "close_cmd is the gripper slide command (0 = fully closed); the finger "
            "stroke / grip-force calibration is still PARAM-GRIP-STROKE UNKNOWN"
        ),
        "contact_channel": "mjData.contact + mj_contactForce (Gazebo contact topic has no publisher in this build)",
        "trials": [],
    }

    for friction in frictions:
        xml = _build_xml(model_text, friction)
        tmp = model_path.with_name(f"_dtc_crm_tmp_{int(friction * 100)}.xml")
        tmp.write_text(xml, encoding="utf-8")
        try:
            model = mujoco.MjModel.from_xml_path(str(tmp))
        finally:
            tmp.unlink(missing_ok=True)
        # Match the pad friction to the swept value, otherwise max() masks it.
        for geom in range(model.ngeom):
            body = model.geom_bodyid[geom]
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
            if (name in ("gripper_link1", "gripper_link2") and model.geom_contype[geom] == 1) \
                    or name == "dtc_tray":
                model.geom_friction[geom] = [friction, 0.005, 0.0005]
        for close_cmd in closes:
            trial = _run_trial(mujoco, model, friction, close_cmd)
            trial.update(_classify(trial))
            evidence["trials"].append(trial)
            print(f"friction {friction} close {close_cmd}: {trial['c3']} lift "
                  f"{trial['lift_m']} slip {trial['hold_slip_m']} "
                  f"F {trial['peak_force_lift_N']} N pairs {trial['max_pairs_close']}")

    outcomes = [t["c3"] for t in evidence["trials"]]
    evidence["c2"] = "CONTACT_DETECTED" if all(t["c2"] == "CONTACT_DETECTED"
                                               for t in evidence["trials"]) else "PARTIAL"
    evidence["c3"] = "LIFTED" if all(o == "LIFTED" for o in outcomes) else "NOT_ALL_LIFTED"
    evidence["lifted_fraction"] = round(sum(o == "LIFTED" for o in outcomes) / len(outcomes), 3)
    evidence["nominal"] = next(
        (t for t in evidence["trials"] if t["friction"] == 0.30 and t["close_cmd"] == 0.0),
        evidence["trials"][0],
    )
    evidence["claims_allowed"] = [
        "gripper-object contact occurs with recorded pairs, normal force and penetration",
        "the tray is lifted and held for 0.5 s in this MuJoCo model under the listed friction",
    ]
    evidence["claims_forbidden"] = [
        "grip force calibration (finger stroke still unknown)",
        "PETG-HF friction measurement (literature/assumption only)",
        "real-robot grasp success, seating accuracy or insertion capability",
        "Gazebo-MuJoCo agreement (single-engine contact evidence)",
    ]
    evidence["outcome"] = f"C2_{evidence['c2']}_C3_{evidence['c3']}"

    if args.render and args.frames:
        frames_dir = Path(args.frames)
        frames_dir.mkdir(parents=True, exist_ok=True)
        nominal_friction = 0.30
        xml = _build_xml(model_text, nominal_friction)
        tmp = model_path.with_name("_dtc_crm_tmp_render.xml")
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
                model.geom_friction[geom] = [nominal_friction, 0.005, 0.0005]
        evidence["frames"] = _render_frames(mujoco, model, frames_dir,
                                            nominal_friction, GRIPPER_CLOSE)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}: {evidence['outcome']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
