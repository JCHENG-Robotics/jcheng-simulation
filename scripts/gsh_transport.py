#!/usr/bin/env python3
"""GSH Workstream F: dynamic slip and transport stability.

F1  reproduce the 154 mm C4 transport
F2  characterise the realised trajectory (velocity / acceleration / jerk)
F3  motion-profile variants T0..T4
F4  dynamic-slip attribution by phase
F5  graded accuracy levels A..D (5.0 / 2.0 / 1.0 / 0.4 mm), pre-registered
F6  accuracy-time trade-off

T0 hands the position servo a single joint-space step. T1 does the same and
measures only after convergence. T2 replaces the step with a slower Cartesian
trajectory (reduced acceleration); T3 uses a minimum-jerk profile at the same
duration as the realised T0 motion; T4 slows down when measured T_E_O drift
crosses a threshold (ORACLE drift signal).

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_transport.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

#: Realised duration of the T0 transport motion, seconds (from A_baseline logs).
T0_MOTION_S = 1.05


VARIANTS = {
    "T0": dict(transport_profile="step", lift_profile="step"),
    "T2": dict(transport_profile="minjerk", transport_s=2.0, lift_profile="step"),
    "T3": dict(transport_profile="minjerk", transport_s=T0_MOTION_S, lift_profile="step"),
    "T3_smooth_lift": dict(transport_profile="minjerk", transport_s=T0_MOTION_S,
                           lift_profile="minjerk", lift_s=1.2),
    "T4": dict(transport_profile="adaptive", transport_s=T0_MOTION_S,
               lift_profile="step", drift_threshold_mm=0.2),
}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    ap.add_argument("--friction", type=float, default=0.30)
    ap.add_argument("--decimate", type=int, default=10)
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "F_transport")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["F1", "F2", "F3", "F4", "F5", "F6"],
        "levels_mm": lab.LEVELS_MM,
        "levels_preregistered": True,
        "t0_motion_s": T0_MOTION_S,
    })}

    out = []
    for label, kw in VARIANTS.items():
        spec = lab.EpisodeSpec(friction=args.friction, **kw)
        print(f"== {label}")
        res, log = lab.run_episode(spec, rd.path, decimate=args.decimate)
        res["label"] = label
        out.append(res)
        rd.write(f"log_{label}.json", log.to_json())
        t = res["transport"]
        print(f"   err={t['error_mm']:7.3f} mm  levels={[k for k, v in t['levels'].items() if v]}  "
              f"drift_lift={res['relative_motion'].get('lift',{}).get('object_drift_mm')}  "
              f"drift_xport={t['object_drift_mm']}  "
              f"peak_v={t['motion'].get('peak_speed_mm_s')} peak_a={t['motion'].get('peak_accel_mm_s2')} "
              f"dur={t['motion'].get('duration_s')}")
    results["runs"] = out

    rd.write("F_transport.json", results)
    print(f"\nwrote {rd.path/'F_transport.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
