#!/usr/bin/env python3
"""GSH Workstream C: gripper kinematics, actuator semantics, grip characterization.

C1  mapping audit: commanded aperture, achieved aperture, finger stroke
C2  actuator audit: command vs actuator force vs contact normal, kept separate
C3  simulated grip response curve (model-internal only, NOT a hardware rating)
C4  closure-policy comparison: original overclosure vs contact-limited vs
    force-limited closure
C5  contact-force validity: manifold points, physical contacts, frames, units

The DTC-CRM sweep varied the closure command over 0.00/0.02/0.04 while the tray
is 86 mm wide, i.e. every tested command asked the pads to close 46-86 mm past
the object. This workstream tests the contact-limited regime that was never
sampled, and reports both regimes.

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_gripper.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

import mujoco  # noqa: E402


# --------------------------------------------------------------------------
# C1 mapping audit
# --------------------------------------------------------------------------


def mapping_audit(out_dir: Path) -> dict:
    """Pad-face gap vs commanded aperture, with no object present."""
    cfg = lab.SceneConfig(pad=lab.G0_ORIGINAL, friction=0.30, include_tray=False)
    model, path = lab.load_model(cfg, out_dir / "scenes")
    data = mujoco.MjData(model)
    b1 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link1")
    b2 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "gripper_link2")
    G1 = [g for g in range(model.ngeom) if model.geom_bodyid[g] == b1 and model.geom_contype[g]]
    G2 = [g for g in range(model.ngeom) if model.geom_bodyid[g] == b2 and model.geom_contype[g]]
    rows = []
    for cmd in (0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.09, 0.1):
        d = mujoco.MjData(model)
        d.ctrl[:6] = lab.WAYPOINTS["grasp"]
        d.ctrl[6] = cmd
        for _ in range(4000):
            mujoco.mj_step(model, d)
        gap = min(mujoco.mj_geomDistance(model, d, a, b, 1.0, None) for a in G1 for b in G2)
        rows.append({
            "commanded_aperture_mm": round(cmd * 1000.0, 4),
            "achieved_aperture_mm": round(float(d.qpos[6]) * 1000.0, 4),
            "pad_face_gap_mm": round(gap * 1000.0, 4),
            "finger1_mm": round(float(d.qpos[7]) * 1000.0, 4),
            "finger2_mm": round(float(d.qpos[8]) * 1000.0, 4),
        })
    # Pad face extents, in the finger body frame, measured from the collision geoms.
    pad_extents = []
    for g in sorted(set(G1)):
        pad_extents.append({
            "geom": mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g),
            "half_extent_mm": [round(float(v) * 1000.0, 4) for v in model.geom_size[g]],
            "full_extent_mm": [round(float(v) * 2000.0, 4) for v in model.geom_size[g]],
            "local_pos_mm": [round(float(v) * 1000.0, 4) for v in model.geom_pos[g]],
        })
    return {
        "sweep": rows,
        "pad_collision_geoms": pad_extents,
        "pad_contact_face_model_mm": [
            round(sum(float(model.geom_size[g][0]) * 2000.0 for g in G1), 3),
            round(float(model.geom_size[G1[0]][1]) * 2000.0, 3),
        ],
        "pad_contact_face_measured_mm": list(lab.PAD_FACE_MEASURED_MM),
        "pad_thickness_model_mm": round(float(model.geom_size[G1[0]][2]) * 2000.0, 3),
        "pad_thickness_measured": "UNKNOWN",
        "finger_stroke_model_mm": lab.FINGER_STROKE_MODEL_MM,
        "finger_stroke_recorded_mm": lab.FINGER_STROKE_RECORDED_MM,
        "stroke_delta_mm": round(lab.FINGER_STROKE_RECORDED_MM - lab.FINGER_STROKE_MODEL_MM, 3),
        "semantics_note": (
            "MuJoCo box `size` is the HALF-extent. The two G0 pad boxes are "
            "27 x 20 x 3 mm each, so the modelled face is 54 x 20 mm, not the "
            "13.5 x 10 x 1.5 mm stated in the DTC-CRM report."
        ),
        "scene_file": path.name,
    }


# --------------------------------------------------------------------------
# C2/C3 force chain and response curve
# --------------------------------------------------------------------------


def force_chain(close_cmds, *, friction=0.30, pad=None, out_dir: Path) -> list[dict]:
    """Close on the tray and record the whole force chain at equilibrium."""
    pad = pad or lab.G0_ORIGINAL
    cfg = lab.SceneConfig(pad=pad, friction=friction)
    model, path = lab.load_model(cfg, out_dir / "scenes")
    rows = []
    for cmd in close_cmds:
        data = mujoco.MjData(model)
        fr = lab.Frames(model, mujoco)
        for _ in range(1500):
            mujoco.mj_step(model, data)
        data.ctrl[:6] = lab.WAYPOINTS["pre_grasp"]
        data.ctrl[6] = lab.GRIPPER_OPEN
        for _ in range(2500):
            mujoco.mj_step(model, data)
        data.ctrl[:6] = lab.WAYPOINTS["grasp"]
        for _ in range(2500):
            mujoco.mj_step(model, data)
        pre = data.xpos[fr.tray].copy()
        data.ctrl[6] = cmd
        peak = {"act": 0.0, "nrm": 0.0, "tan": 0.0, "pen": 0.0, "pairs": 0,
                "max_single": 0.0}
        for _ in range(4000):
            mujoco.mj_step(model, data)
            peak["act"] = max(peak["act"], abs(float(data.actuator_force[6])))
            nrm = tan = pen = 0.0
            n = 0
            mx = 0.0
            for i in range(data.ncon):
                c = data.contact[i]
                b1, b2 = int(model.geom_bodyid[c.geom1]), int(model.geom_bodyid[c.geom2])
                if fr.tray not in (b1, b2):
                    continue
                f = np.zeros(6)
                mujoco.mj_contactForce(model, data, i, f)
                if b1 in (fr.ee, ) :
                    pass
                name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b1) or ""
                name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b2) or ""
                if name1.startswith("gripper_link") or name2.startswith("gripper_link"):
                    n += 1
                    # Contact frame: f[0] normal, f[1:3] friction, f[3:] torque.
                    nrm += abs(float(f[0]))
                    tan += float(np.linalg.norm(f[1:3]))
                    mx = max(mx, abs(float(f[0])))
                    pen = max(pen, -float(c.dist))
            peak["nrm"] = max(peak["nrm"], nrm)
            peak["tan"] = max(peak["tan"], tan)
            peak["pen"] = max(peak["pen"], pen)
            peak["pairs"] = max(peak["pairs"], n)
            peak["max_single"] = max(peak["max_single"], mx)
        post = data.xpos[fr.tray].copy()
        gap = float(data.qpos[6]) * 1000.0
        rows.append({
            "friction": friction,
            "commanded_aperture_mm": round(cmd * 1000.0, 3),
            "achieved_aperture_mm": round(gap, 3),
            "overclosure_mm": round(lab.TRAY_DIMS_MM[1] - gap, 3),
            "actuator_force_N": round(peak["act"], 4),
            "contact_manifold_points": peak["pairs"],
            "physical_contacts_est": peak["pairs"] // 4,
            "sum_normal_force_N": round(peak["nrm"], 4),
            "sum_tangential_force_N": round(peak["tan"], 4),
            "max_single_point_normal_N": round(peak["max_single"], 4),
            "max_penetration_mm": round(peak["pen"] * 1000.0, 4),
            "tray_disp_during_close_mm": round(float(np.linalg.norm(post - pre)) * 1000.0, 4),
            "grasp_present": bool(peak["nrm"] > 0.0),
        })
    return rows


# --------------------------------------------------------------------------
# C4 closure policies, measured through a full pick / lift / hold / transport
# --------------------------------------------------------------------------


def closure_policy_episode(close_cmd: float, *, friction=0.30, pad=None,
                           hold_s=0.5, out_dir: Path) -> dict:
    spec = lab.EpisodeSpec(pad=pad or lab.G0_ORIGINAL, friction=friction,
                           close_cmd=close_cmd, hold_s=hold_s)
    res, _ = lab.run_episode(spec, out_dir)
    return res


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "C_gripper")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["C1", "C2", "C3", "C4", "C5"],
    })}

    print("== C1 mapping audit")
    results["mapping"] = mapping_audit(rd.path)
    print(f"   model face {results['mapping']['pad_contact_face_model_mm']} mm vs "
          f"measured {results['mapping']['pad_contact_face_measured_mm']} mm")

    print("== C2/C3 force chain, overclosure regime (the DTC-CRM regime)")
    over = force_chain([0.0, 0.02, 0.04, 0.08], out_dir=rd.path)
    for r in over:
        print(f"   cmd={r['commanded_aperture_mm']:7.1f} mm gap={r['achieved_aperture_mm']:7.2f} "
              f"overclose={r['overclosure_mm']:7.1f} actF={r['actuator_force_N']:6.2f} "
              f"sumN={r['sum_normal_force_N']:6.2f} pen={r['max_penetration_mm']:5.2f}")

    print("== C2/C3 force chain, contact-limited regime (never sampled by DTC-CRM)")
    contact = force_chain([0.082, 0.083, 0.084, 0.085, 0.086, 0.087], out_dir=rd.path)
    for r in contact:
        print(f"   cmd={r['commanded_aperture_mm']:7.1f} mm gap={r['achieved_aperture_mm']:7.2f} "
              f"overclose={r['overclosure_mm']:7.2f} actF={r['actuator_force_N']:6.2f} "
              f"sumN={r['sum_normal_force_N']:6.2f} pen={r['max_penetration_mm']:5.3f}")
    results["force_chain_overclosure"] = over
    results["force_chain_contact_limited"] = contact

    print("== C4 closure policies through a full episode")
    policies = [("original_overclosure", 0.0), ("dtc_closure_0.04", 0.04),
                ("contact_limited_85.0", 0.085), ("contact_limited_85.5", 0.0855)]
    eps = []
    for name, cmd in policies:
        res = closure_policy_episode(cmd, out_dir=rd.path)
        eps.append({
            "policy": name, "close_cmd": cmd,
            "lift_height_mm": res["lift"]["height_mm"],
            "grasp_present": res["hold"]["grasp_present"],
            "hold_slip_mm": res["hold"]["slip_mm"],
            "transport_error_mm": res["transport"]["error_mm"],
            "levels": res["transport"]["levels"],
            "tray_disp_during_close_mm": res["grasp"]["tray_disp_during_close_mm"],
            "object_drift_lift_mm": res["relative_motion"].get("lift", {}).get("object_drift_mm"),
            "object_drift_transport_mm": res["transport"]["object_drift_mm"],
            "max_sum_normal_N": res["contact_summary"]["max_sum_normal_N"],
        })
        print(f"   {name:22s} grasp={str(res['hold']['grasp_present']):5s} "
              f"lift={res['lift']['height_mm']:7.2f} hold={res['hold']['slip_mm']:6.3f} "
              f"xport_err={res['transport']['error_mm']} "
              f"drift_lift={eps[-1]['object_drift_lift_mm']}")
    results["closure_policies"] = eps

    rd.write("C_gripper.json", results)
    print(f"\nwrote {rd.path/'C_gripper.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
