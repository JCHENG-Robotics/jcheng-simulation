#!/usr/bin/env python3
"""GSH Workstream A + C: baseline reproduction, force chain, failure attribution.

Phase 0 audit of the DTC-CRM baseline (GSH-B0-CRM-REPRODUCTION):

  A1  freeze the baseline parameters and hash them
  A2  reproduce C2 contact / C3 grasp-lift-hold / C4 transport
  A3  continuous per-step state logging
  A4  object-to-gripper relative transform T_E_O
  A5  failure attribution (grasp offset / arm tracking / object drift / env)
  C2  actuator semantics: command, actuator force, contact normal, penetration
  C3  simulated grip response curve

OFFLINE ONLY. No device, no CAN, no real motion, no network.

Usage:
    python scripts/gsh_baseline.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

import mujoco  # noqa: E402


def grip_response(close_cmd: float, *, pad=None, friction=0.30, steps: int = 4000,
                  out_dir: Path) -> dict:
    """Close on the tray and record the force chain at equilibrium.

    Command, achieved aperture, actuator force, contact normal sum and
    penetration are five different quantities and are kept separate.
    """
    pad = pad or lab.G0_ORIGINAL
    cfg = lab.SceneConfig(pad=pad, friction=friction, close_cmd=close_cmd)
    model, path = lab.load_model(cfg, out_dir / "scenes")
    data = mujoco.MjData(model)
    fr = lab.Frames(model, mujoco)
    for _ in range(1500):
        mujoco.mj_step(model, data)
    for wp, g in (("pre_grasp", lab.GRIPPER_OPEN), ("grasp", lab.GRIPPER_OPEN)):
        data.ctrl[:6] = lab.WAYPOINTS[wp]
        data.ctrl[6] = g
        for _ in range(3000):
            mujoco.mj_step(model, data)
    pre = data.xpos[fr.tray].copy()
    data.ctrl[6] = close_cmd
    peak = {"act": 0.0, "nrm": 0.0, "tan": 0.0, "pen": 0.0, "pairs": 0, "single": 0.0}
    for _ in range(steps):
        mujoco.mj_step(model, data)
        peak["act"] = max(peak["act"], abs(float(data.actuator_force[6])))
        nrm = tan = pen = 0.0
        n = 0
        single = 0.0
        for i in range(data.ncon):
            c = data.contact[i]
            b1, b2 = int(model.geom_bodyid[c.geom1]), int(model.geom_bodyid[c.geom2])
            if fr.tray not in (b1, b2):
                continue
            n1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b1) or ""
            n2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b2) or ""
            if not (n1.startswith("gripper_link") or n2.startswith("gripper_link")):
                continue
            f = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, f)
            n += 1
            # Contact frame: f[0] normal, f[1:3] friction, f[3:] torque.
            mag = abs(float(f[0]))
            nrm += mag
            tan += float(np.linalg.norm(f[1:3]))
            single = max(single, mag)
            pen = max(pen, -float(c.dist))
        peak["nrm"] = max(peak["nrm"], nrm)
        peak["tan"] = max(peak["tan"], tan)
        peak["pen"] = max(peak["pen"], pen)
        peak["pairs"] = max(peak["pairs"], n)
        peak["single"] = max(peak["single"], single)
    post = data.xpos[fr.tray].copy()
    gap = float(data.qpos[6]) * 1000.0
    return {
        "pad": pad.key,
        "friction": friction,
        "commanded_aperture_mm": round(close_cmd * 1000.0, 4),
        "achieved_aperture_mm": round(gap, 4),
        "overclosure_mm": round(lab.TRAY_DIMS_MM[1] - gap, 4),
        "actuator_force_N": round(peak["act"], 4),
        "contact_manifold_points": peak["pairs"],
        "physical_contacts_est": peak["pairs"] // 4,
        "sum_normal_force_N": round(peak["nrm"], 4),
        "sum_tangential_force_N": round(peak["tan"], 4),
        "max_single_manifold_normal_N": round(peak["single"], 4),
        "max_penetration_mm": round(peak["pen"] * 1000.0, 4),
        "tray_disp_during_close_mm": round(float(np.linalg.norm(post - pre)) * 1000.0, 4),
        "grasp_present": bool(peak["nrm"] > 0.0),
        "scene_file": path.name,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    ap.add_argument("--hold", type=float, default=0.5)
    ap.add_argument("--decimate", type=int, default=10)
    ap.add_argument("--skip-curve", action="store_true")
    args = ap.parse_args()

    rd = lab.RunDir(Path(args.out), "A_baseline")
    manifest = lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["A1", "A2", "A3", "A4", "A5", "C2", "C3"],
        "model": str(lab.base_model_path()),
        "meshdir": str((lab.model_dir().parent.parent / "agx_arm_urdf").resolve()),
        "measured_pad_face_mm": list(lab.PAD_FACE_MEASURED_MM),
        "pad_thickness_assumed_mm": lab.PAD_THICKNESS_ASSUMED_MM,
        "finger_stroke_recorded_mm": lab.FINGER_STROKE_RECORDED_MM,
        "finger_stroke_model_mm": lab.FINGER_STROKE_MODEL_MM,
        "levels_mm": lab.LEVELS_MM,
        "baseline_tag": "GSH-B0-CRM-REPRODUCTION",
    })
    results = {"manifest": manifest}

    if not args.skip_curve:
        curve = []
        for cmd in (0.0, 0.02, 0.04, 0.06, 0.08, 0.082, 0.084, 0.085, 0.086):
            row = grip_response(cmd, out_dir=rd.path)
            curve.append(row)
            print(f"  cmd={row['commanded_aperture_mm']:7.1f} gap={row['achieved_aperture_mm']:7.2f} "
                  f"actF={row['actuator_force_N']:7.3f} sumN={row['sum_normal_force_N']:7.3f} "
                  f"pen={row['max_penetration_mm']:6.3f} pairs={row['contact_manifold_points']} "
                  f"disp={row['tray_disp_during_close_mm']}")
        results["grip_response_curve"] = curve

    grid = []
    for friction in (0.20, 0.30, 0.40):
        for close_cmd in (0.0, 0.04):
            label = f"mu{friction:.2f}_close{close_cmd:.2f}"
            spec = lab.EpisodeSpec(friction=friction, close_cmd=close_cmd,
                                   hold_s=args.hold)
            print(f"== baseline {label}")
            res, log = lab.run_episode(spec, rd.path, decimate=args.decimate)
            res["label"] = label
            grid.append(res)
            rd.write(f"log_{label}.json", log.to_json())
            print(f"   lift={res['lift']['height_mm']:.2f} hold_slip={res['hold']['slip_mm']:.3f} "
                  f"xport_err={res['transport']['error_mm']:.3f} "
                  f"drift_lift={res['relative_motion'].get('lift',{}).get('object_drift_mm')} "
                  f"drift_xport={res['transport']['object_drift_mm']} "
                  f"converged={res['all_phases_converged']}")
    results["baseline_grid"] = grid

    rd.write("A_baseline.json", results)
    print(f"\nwrote {rd.path/'A_baseline.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
