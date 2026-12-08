#!/usr/bin/env python3
"""GSH Workstream G: virtual mechanical self-centering study.

This is a VIRTUAL mechanism study. It does not modify a real gripper and it
generates no hardware-deployment conclusion. Every candidate is labelled
SIMULATION CONCEPT / NOT HARDWARE VALIDATED.

G1  baseline: the measured flat pad
G2  candidates: flat (control), V centering surface at two half-angles,
    compliant contact
G3  physical constraints: opening envelope, finger travel, tray access,
    collision interference, release, jamming (checked in `validity` upstream)
G4  fair comparison: same tray pose distribution, mass, trajectory, clamp
    command and metrics; the flat pad is re-run as the control
G5  metrics: closure-induced push, grasp success, static slip, dynamic slip,
    transport error
G6  manufacturing readiness: dimensions only, no fabrication

A candidate only counts as self-centering if it changes the *slope* of the
offset-to-outcome curve, not merely its level.

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_selfcentering.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402


CONDITIONS = {
    "flat_G1": dict(),
    "v_groove_20deg": dict(centering_angle_deg=20.0),
    "v_groove_30deg": dict(centering_angle_deg=30.0),
    "compliant_solref": dict(pad_solref="0.02 1"),
}


def run(offset_y_mm: float, kw: dict, *, out_dir: Path, lift_profile="step") -> dict:
    spec = lab.EpisodeSpec(
        pad=lab.G1_MEASURED, friction=0.30, lift_profile=lift_profile,
        grasp_offset=(0.0, offset_y_mm / 1000.0, 0.0),
        lift_s=1.2, transport_profile=lift_profile, transport_s=1.05, **kw,
    )
    res, log = lab.run_episode(spec, out_dir)
    return {
        "offset_y_mm": offset_y_mm,
        "lift_profile": lift_profile,
        "grasp_present": res["hold"]["grasp_present"],
        "lift_height_mm": res["lift"]["height_mm"],
        "close_push_mm": res["grasp"]["tray_disp_during_close_mm"],
        "hold_slip_mm": res["hold"]["slip_mm"],
        "transport_error_mm": res["transport"]["error_mm"],
        "levels": res["transport"]["levels"],
        "drift_lift_mm": res["relative_motion"].get("lift", {}).get("object_drift_mm"),
        "drift_transport_mm": res["transport"]["object_drift_mm"],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "G_selfcentering")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["G1", "G2", "G3", "G4", "G5", "G6"],
        "identity": "SIMULATION CONCEPT / NOT HARDWARE VALIDATED",
        "note": "virtual mechanism study only; the real gripper is unmodified",
        "controls": "flat pad re-run over the same offset grid as the control",
    })}

    offsets = (0.0, 0.5, 1.0, 2.0, 3.0)
    table = []
    for name, kw in CONDITIONS.items():
        for off in offsets:
            row = run(off, kw, out_dir=rd.path)
            row["condition"] = name
            row.update({k: v for k, v in kw.items()})
            table.append(row)
            print(f"   {name:18s} y={off:4.1f} grasp={str(row['grasp_present']):5s} "
                  f"push={row['close_push_mm']:8.2f} lift={row['lift_height_mm']:8.3f} "
                  f"xport={row['transport_error_mm']:8.3f}")
    results["offset_table"] = table

    print("== smooth-motion cross-check (does the ranking survive T3?)")
    smooth = []
    for name in ("flat_G1", "v_groove_20deg"):
        for off in (0.0, 1.0):
            row = run(off, CONDITIONS[name], out_dir=rd.path, lift_profile="minjerk")
            row["condition"] = name
            smooth.append(row)
            print(f"   {name:18s} y={off:4.1f} grasp={str(row['grasp_present']):5s} "
                  f"xport={row['transport_error_mm']:8.3f}")
    results["smooth_cross_check"] = smooth

    summary = {}
    for name in CONDITIONS:
        rows = [r for r in table if r["condition"] == name]
        ok = [r for r in rows if r["grasp_present"]]
        summary[name] = {
            "grasp_success": f"{len(ok)}/{len(rows)}",
            "mean_xport_error_mm": round(float(np.mean([r["transport_error_mm"] for r in ok])), 4) if ok else None,
            "max_xport_error_mm": round(float(max(r["transport_error_mm"] for r in ok)), 4) if ok else None,
            "mean_close_push_mm": round(float(np.mean([r["close_push_mm"] for r in rows])), 4),
            "max_close_push_mm": round(float(max(r["close_push_mm"] for r in rows)), 4),
        }
    results["summary"] = summary
    for name, s in summary.items():
        print(f"   SUMMARY {name:18s} grasp={s['grasp_success']} "
              f"mean_xport={s['mean_xport_error_mm']} "
              f"max_push={s['max_close_push_mm']}")

    rd.write("G_selfcentering.json", results)
    print(f"\nwrote {rd.path/'G_selfcentering.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
