#!/usr/bin/env python3
"""DTC-CRM parameter sensitivity ensemble (Tier 2, offline MuJoCo).

Repeats the C4 carry-and-place sequence over the parameters that are still open,
instead of inventing a single "likely" value:

  friction  0.20 / 0.30 / 0.40   PETG-HF pair, literature bracket only
  closure   0.00 / 0.02 / 0.04   finger stroke uncalibrated (PARAM-GRIP-STROKE)
  mass      0.069 / 0.120 / 0.200 kg  69 g is measured empty; loaded mass unknown

Every combination does pick -> lift -> carry to the slot and reports the arrival
error, lift height, peak grip force and whether the tray stayed grasped. The
clearance probe is repeated across friction so the 0.25 mm alignment result is
not a single-parameter accident.

Question this answers: does ANY point of the open parameter box let the tray
arrive within the alignment the slot needs? If the answer is uniformly no, the
negative C5 result is a property of the modelled grasp, not of one guessed value.

OFFLINE ONLY. No device, no real motion.

Usage:
    MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_sensitivity.py \
        --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
        --out evidence/20261208_crm/sensitivity.json
"""

from __future__ import annotations

import argparse
import importlib.util
import itertools
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def _load_helper():
    spec = importlib.util.spec_from_file_location("crm_c4c5", HERE / "dtc_crm_mujoco_c4c5.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _model_for(mujoco, helper, model_text: str, model_dir: Path, mass: float, friction: float):
    tray = helper.TRAY_BLOCK.format(
        x=helper.PICK_X, mass=mass, ix=helper.TRAY_INERTIA[0], iy=helper.TRAY_INERTIA[1],
        iz=helper.TRAY_INERTIA[2], mu=friction)
    xml = model_text.replace(
        "</worldbody>", tray + helper.PLATE_BLOCK.format(x=helper.SLOT_X) + "</worldbody>")
    tmp = model_dir / "_dtc_crm_sens_tmp.xml"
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
            model.geom_friction[geom] = [friction, 0.005, 0.0005]
    return model


def _carry(mujoco, helper, model, close_cmd: float) -> dict:
    runner = helper.Runner(mujoco, model)
    runner.settle()
    runner.drive(helper.WAYPOINTS["pick_pre"], helper.GRIPPER_OPEN, 3000, "pre", settle=True)
    runner.drive(helper.WAYPOINTS["pick"], helper.GRIPPER_OPEN, 3000, "descend", settle=True)
    runner.drive(helper.WAYPOINTS["pick"], close_cmd, 500, "close")
    after_close = runner.tray_pos()
    runner.drive(helper.WAYPOINTS["lift"], close_cmd, 3000, "lift", settle=True)
    lifted = runner.tray_pos()
    runner.drive(helper.WAYPOINTS["above_slot"], close_cmd, 5000, "transport", settle=True)
    transported = runner.tray_pos()
    error_mm = round(float(np.hypot(transported[0] - helper.SLOT_X,
                                    transported[1] - helper.SLOT_Y)) * 1000.0, 3)
    lift_mm = round((lifted[2] - after_close[2]) * 1000.0, 2)
    return {
        "close_cmd": close_cmd,
        "gripper_qpos_after_close": runner.log[2]["gripper_qpos"],
        "lift_mm": lift_mm,
        "transport_error_mm": error_mm,
        "peak_grip_force_N": round(max(p["peak_grip_force_N"] for p in runner.log), 3),
        "grasp_retained": bool(error_mm < 20.0),
        "meets_025mm": bool(error_mm <= 0.25),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()

    import mujoco

    helper = _load_helper()
    model_path = Path(args.model).expanduser()
    model_text = model_path.read_text(encoding="utf-8")

    evidence = {
        "task": "DTC-CRM-20261208-G1",
        "workstream": "E-parameter-sensitivity",
        "engine": f"MuJoCo {mujoco.__version__}",
        "offline_only": True,
        "hardware_access": False,
        "grid": {"friction": [0.2, 0.3, 0.4], "closure": [0.0, 0.02, 0.04],
                 "mass_kg": [0.069, 0.12, 0.20]},
        "provenance": {
            "friction": "bracket only; PETG-HF pair value not measured",
            "closure": "gripper command; finger stroke semantics unresolved",
            "mass": "0.069 kg measured empty; loaded mass unknown",
        },
        "alignment_requirement_mm": 0.25,
        "scenarios": [],
    }

    for friction, mass in itertools.product(evidence["grid"]["friction"],
                                            evidence["grid"]["mass_kg"]):
        model = _model_for(mujoco, helper, model_text, model_path.parent, mass, friction)
        for close_cmd in evidence["grid"]["closure"]:
            result = _carry(mujoco, helper, model, close_cmd)
            evidence["scenarios"].append({"friction": friction, "mass_kg": mass, **result})
            print(f"friction {friction:.2f} mass {mass:.3f} close {close_cmd:.2f}: "
                  f"lift {result['lift_mm']:.1f} mm error {result['transport_error_mm']:.2f} mm "
                  f"retained {result['grasp_retained']}")

    # Clearance probe across friction and offset: is 0.25 mm always passable?
    evidence["clearance_probe"] = []
    for friction in evidence["grid"]["friction"]:
        model = _model_for(mujoco, helper, model_text, model_path.parent, 0.069, friction)
        for offset in (0.2, 0.25, 0.3, 0.4, 0.5):
            result = helper._insertion_tolerance_probe(mujoco, model, offset, 0.0)
            evidence["clearance_probe"].append({"friction": friction, "offset_mm": offset,
                                                "entered": result["entered"],
                                                "jam_force_N": result["jam_force_N"]})
            print(f"probe friction {friction:.2f} offset {offset} mm: entered={result['entered']} "
                  f"jam={result['jam_force_N']} N")

    errors = [s["transport_error_mm"] for s in evidence["scenarios"] if s["grasp_retained"]]
    evidence["summary"] = {
        "scenarios": len(evidence["scenarios"]),
        "grasp_retained": sum(s["grasp_retained"] for s in evidence["scenarios"]),
        "meets_alignment": sum(s["meets_025mm"] for s in evidence["scenarios"]),
        "best_transport_error_mm": min((s["transport_error_mm"] for s in evidence["scenarios"]),
                                       default=None),
        "median_transport_error_mm": round(float(np.median(errors)), 3) if errors else None,
        "clearance_passes_at_025mm": sum(1 for p in evidence["clearance_probe"]
                                         if p["offset_mm"] == 0.25 and p["entered"]),
        "clearance_runs_at_025mm": sum(1 for p in evidence["clearance_probe"]
                                       if p["offset_mm"] == 0.25),
    }
    evidence["outcome"] = (
        "NO_PARAMETER_COMBINATION_MEETS_ALIGNMENT"
        if evidence["summary"]["meets_alignment"] == 0
        else "SOME_COMBINATION_MEETS_ALIGNMENT")
    evidence["claims_allowed"] = [
        "the negative C4/C5 result holds across the open friction/closure/mass box",
        "the 0.25 mm alignment requirement is not sensitive to friction in 0.2-0.4",
    ]
    evidence["claims_forbidden"] = [
        "any of these parameter values being the real ones",
        "real-robot reliability across the box",
    ]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}: {evidence['outcome']} ({evidence['summary']})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
