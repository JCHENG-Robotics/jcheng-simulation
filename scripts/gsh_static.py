#!/usr/bin/env python3
"""GSH Workstream E: static grasp stability, separated from transport.

E1  static hold is a separate experiment from transport
E2  hold duration 0.5 / 2 / 5 / 10 s (simulation budget, not a hardware rating)
E3  static metrics: vertical / horizontal slip, drift norm and rate, rotation,
    contact distribution, grasp loss, penetration
E4  friction sensitivity, including a direct test of MuJoCo's contact-friction
    combination rules (geom priority, element-wise max) rather than assuming
    that editing one geom changes the effective coefficient
E5  friction x clamp-force interaction

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_static.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

import mujoco  # noqa: E402

HOLD_DURATIONS = (0.5, 2.0, 5.0, 10.0)


# --------------------------------------------------------------------------
# E4: what does changing one geom's friction actually do?
# --------------------------------------------------------------------------


def friction_semantics(out_dir: Path) -> dict:
    """Hold one coefficient fixed on one geom and sweep the other.

    With `priority="1"` on the pad boxes MuJoCo takes the higher-priority
    geom's friction outright, so the tray value should be ignored. The test
    proves or refutes that for this model instead of assuming it.
    """
    rows = []
    for pad_mu, tray_mu, note in (
        (0.30, 0.30, "both equal"),
        (0.30, 0.05, "tray lowered, pad priority 1"),
        (0.30, 0.90, "tray raised, pad priority 1"),
        (0.05, 0.30, "pad lowered, tray 0.30"),
        (0.90, 0.30, "pad raised, tray 0.30"),
    ):
        cfg = lab.SceneConfig(friction=pad_mu, tray_mu=tray_mu)
        model, _ = lab.load_model(cfg, out_dir / "scenes")
        data = mujoco.MjData(model)
        fr = lab.Frames(model, mujoco)
        for _ in range(1500):
            mujoco.mj_step(model, data)
        for wp in ("pre_grasp", "grasp"):
            data.ctrl[:6] = lab.WAYPOINTS[wp]
            data.ctrl[6] = lab.GRIPPER_OPEN
            for _ in range(3000):
                mujoco.mj_step(model, data)
        data.ctrl[6] = 0.0
        for _ in range(4000):
            mujoco.mj_step(model, data)
        # Effective coefficients of the live finger-tray contacts.
        eff = []
        for i in range(data.ncon):
            c = data.contact[i]
            b1, b2 = int(model.geom_bodyid[c.geom1]), int(model.geom_bodyid[c.geom2])
            if fr.tray not in (b1, b2):
                continue
            n1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b1) or ""
            n2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b2) or ""
            if n1.startswith("gripper_link") or n2.startswith("gripper_link"):
                eff.append(round(float(c.friction[0]), 6))
        rows.append({
            "pad_geom_friction": pad_mu,
            "tray_geom_friction": tray_mu,
            "note": note,
            "effective_contact_friction": sorted(set(eff)),
            "n_contacts": len(eff),
        })
    return {
        "rows": rows,
        "interpretation": (
            "If the effective coefficient follows the pad value in every row, "
            "the pad geom's priority=1 overrides the tray geom and sweeping the "
            "tray coefficient alone is not a friction experiment."
        ),
    }


# --------------------------------------------------------------------------
# E2/E3: hold duration
# --------------------------------------------------------------------------


def hold_study(hold_s: float, *, friction=0.30, lift_profile="step",
               out_dir: Path) -> dict:
    spec = lab.EpisodeSpec(friction=friction, hold_s=hold_s,
                           lift_profile=lift_profile, transport_profile="step")
    res, log = lab.run_episode(spec, out_dir)
    hold_rows = [r for r in log.rows if r.phase == "hold"]
    lift_settle = [r for r in log.rows if r.phase == "lift_settle"]
    out = dict(res["hold"])
    out["hold_s"] = hold_s
    out["friction"] = friction
    out["lift_profile"] = lift_profile
    out["lift_height_mm"] = res["lift"]["height_mm"]
    out["transport_error_mm"] = res["transport"]["error_mm"]
    out["levels"] = res["transport"]["levels"]
    if len(hold_rows) >= 2:
        T0 = np.array(hold_rows[0].teo).reshape(4, 4)
        T1 = np.array(hold_rows[-1].teo).reshape(4, 4)
        tr, w = lab.se3_log(lab.rel_pose(T0, T1))
        out["hold_drift_mm"] = round(float(np.linalg.norm(tr)) * 1000.0, 4)
        out["hold_drift_vec_mm"] = [round(float(v) * 1000.0, 4) for v in tr]
        out["hold_rotation_deg"] = round(float(np.degrees(np.linalg.norm(w))), 4)
        dur = max(float(hold_rows[-1].t - hold_rows[0].t), 1e-6)
        out["hold_drift_rate_um_s"] = round(float(np.linalg.norm(tr)) * 1e6 / dur, 4)
        out["hold_peak_drift_mm"] = round(max(
            float(np.linalg.norm(np.array(r.teo).reshape(4, 4)[:3, 3] - T0[:3, 3]))
            for r in hold_rows) * 1000.0, 4)
        out["hold_actual_duration_s"] = round(dur, 4)
    if lift_settle:
        out["settled_gap"] = lift_settle[-1].grip_q
    # Vertical vs horizontal decomposition of the static slip.
    out["slip_vertical_mm"] = res["hold"]["slip_vertical_mm"]
    out["slip_horizontal_mm"] = res["hold"]["slip_horizontal_mm"]
    return out


# --------------------------------------------------------------------------
# E5: friction x clamp-force interaction
# --------------------------------------------------------------------------


def friction_force_grid(frictions, forceranges, *, out_dir: Path) -> list[dict]:
    """Hold the tray statically for 2 s across a friction x clamp-force grid.

    Clamp force is varied only through the actuator forcerange: the position
    servo is saturated in every grasp, so changing kp does nothing (measured,
    see `E5_kp_control_check`). Both the static hold and the dynamic transport
    error are reported, because they respond to different factors.
    """
    rows = []
    for mu in frictions:
        for fr in forceranges:
            spec = lab.EpisodeSpec(friction=mu, close_forcerange=fr, hold_s=2.0)
            res, _ = lab.run_episode(spec, out_dir)
            rows.append({
                "friction": mu,
                "close_forcerange_N": fr,
                "hold_slip_mm": res["hold"]["slip_mm"],
                "hold_drift_mm": res["relative_motion"].get("hold", {}).get("object_drift_mm"),
                "lift_height_mm": res["lift"]["height_mm"],
                "grasp_present": res["hold"]["grasp_present"],
                "max_sum_normal_N": res["contact_summary"]["max_sum_normal_N"],
                "median_sum_normal_N": res["contact_summary"]["median_sum_normal_N"],
                "transport_error_mm": res["transport"]["error_mm"],
                "levels": res["transport"]["levels"],
            })
    return rows


def kp_control_check(*, friction=0.30, out_dir: Path) -> list[dict]:
    """Negative control: kp 200 -> 20000 changes nothing because the servo is
    force-saturated. Recorded so the choice of clamp-force axis is evidenced."""
    rows = []
    for kp in (200.0, 2000.0, 20000.0):
        spec = lab.EpisodeSpec(friction=friction, close_stiffness=kp, hold_s=2.0)
        res, _ = lab.run_episode(spec, out_dir)
        rows.append({
            "close_stiffness_N_per_m": kp,
            "lift_height_mm": res["lift"]["height_mm"],
            "hold_slip_mm": res["hold"]["slip_mm"],
            "max_sum_normal_N": res["contact_summary"]["max_sum_normal_N"],
            "transport_error_mm": res["transport"]["error_mm"],
        })
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "E_static")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["E1", "E2", "E3", "E4", "E5"],
        "hold_durations_s": list(HOLD_DURATIONS),
        "note": "hold durations are a simulation study budget, not hardware capability",
    })}

    print("== E4 friction combination semantics")
    results["friction_semantics"] = friction_semantics(rd.path)
    for r in results["friction_semantics"]["rows"]:
        print(f"   pad={r['pad_geom_friction']:.2f} tray={r['tray_geom_friction']:.2f} "
              f"-> effective {r['effective_contact_friction']}  ({r['note']})")

    print("== E2/E3 hold duration (step lift)")
    holds = []
    for h in HOLD_DURATIONS:
        row = hold_study(h, out_dir=rd.path)
        holds.append(row)
        print(f"   hold={h:4.1f}s slip={row['slip_mm']:7.4f}mm "
              f"vert={row['slip_vertical_mm']:7.4f} horiz={row['slip_horizontal_mm']:7.4f} "
              f"rot={row.get('hold_rotation_deg')} rate={row.get('hold_drift_rate_um_s')}um/s "
              f"grasp={row['grasp_present']}")
    results["hold_durations"] = holds

    print("== E2/E3 hold duration (smooth lift)")
    holds_s = []
    for h in HOLD_DURATIONS:
        row = hold_study(h, lift_profile="minjerk", out_dir=rd.path)
        holds_s.append(row)
        print(f"   hold={h:4.1f}s slip={row['slip_mm']:7.4f}mm "
              f"vert={row['slip_vertical_mm']:7.4f} horiz={row['slip_horizontal_mm']:7.4f} "
              f"rate={row.get('hold_drift_rate_um_s')}um/s grasp={row['grasp_present']}")
    results["hold_durations_smooth_lift"] = holds_s

    print("== E4 friction sensitivity at fixed clamp (hold 2 s)")
    fric = []
    for mu in (0.15, 0.20, 0.30, 0.40, 0.60):
        spec = lab.EpisodeSpec(friction=mu, hold_s=2.0)
        res, _ = lab.run_episode(spec, rd.path)
        fric.append({
            "friction": mu, "hold_slip_mm": res["hold"]["slip_mm"],
            "lift_height_mm": res["lift"]["height_mm"],
            "grasp_present": res["hold"]["grasp_present"],
            "transport_error_mm": res["transport"]["error_mm"],
            "levels": res["transport"]["levels"],
        })
        print(f"   mu={mu:.2f} lift={res['lift']['height_mm']:8.3f} "
              f"hold_slip={res['hold']['slip_mm']:7.4f} grasp={res['hold']['grasp_present']} "
              f"xport={res['transport']['error_mm']:.3f}")
    results["friction_sensitivity"] = fric

    print("== E5 negative control: gripper kp (expected: no effect, force-saturated)")
    kp_rows = kp_control_check(out_dir=rd.path)
    for r in kp_rows:
        print(f"   kp={r['close_stiffness_N_per_m']:7.0f} lift={r['lift_height_mm']:8.3f} "
              f"hold={r['hold_slip_mm']:7.4f} normal={r['max_sum_normal_N']:6.2f}N "
              f"xport={r['transport_error_mm']:.3f}")
    results["E5_kp_control_check"] = kp_rows

    print("== E5 friction x clamp force")
    grid = friction_force_grid((0.15, 0.30, 0.60), (5.0, 10.0, 20.0, 40.0),
                               out_dir=rd.path)
    for r in grid:
        print(f"   mu={r['friction']:.2f} Fmax={r['close_forcerange_N']:5.0f}N "
              f"lift={r['lift_height_mm']:8.3f} hold={r['hold_slip_mm']:7.4f} "
              f"normal={r['median_sum_normal_N']:6.2f}N grasp={r['grasp_present']} "
              f"xport={r['transport_error_mm']:.3f}")
    results["friction_force_grid"] = grid

    rd.write("E_static.json", results)
    print(f"\nwrote {rd.path/'E_static.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
