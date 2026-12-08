#!/usr/bin/env python3
"""GSH Workstream H, confirmatory block 2 (protocol v2).

Why a second block
------------------
Block 1 (`gsh_ablation.py`, protocol `gsh-g1-confirmatory-1`) registered eight
groups and the selection rule chose `B7_oracle`. On inspection, B7 uses
simulator ground truth for the pre-grasp correction and is therefore **not a
deployable configuration**, and the deployable pair (original G0 pads with a
minimum-jerk profile) was never registered as a group at all. That is a design
error in block 1, not a result.

This script does not re-open block 1. It registers a **new** protocol with
**new, disjoint** scenario values and the deployable candidates that block 1
omitted, and applies the same pre-declared selection rule to it. Block 1's
protocol hash and results stay untouched as evidence.

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_confirm2.py --out evidence/20261208_gsh
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gsh_lab as lab  # noqa: E402

#: Held-out 2 scenarios. Disjoint from block 1 dev and held-out values.
HELD2_X_MM = (-1.6, -0.6, 0.6, 1.6)
HELD2_Y_MM = (0.3, 0.45)
HELD2_FRICTION = (0.22, 0.38)

GROUPS = {
    # Control: the frozen DTC-CRM configuration.
    "B0_original": dict(geom="G0", trajectory="step", correction=False),
    # Deployable: original pads, minimum-jerk lift and transport, no centering.
    "B8_smooth_only": dict(geom="G0", trajectory="minjerk", correction=False),
    # Deployable: virtual self-centering pad + minimum-jerk motion.
    "B9_selfcentering_smooth": dict(geom="V20", trajectory="minjerk", correction=False),
    # Upper bound: oracle pre-grasp centering (NOT deployable).
    "B10_oracle_bound": dict(geom="G0", trajectory="minjerk", correction=True),
}


def _spec(group: str, x_mm: float, y_mm: float, friction: float) -> lab.EpisodeSpec:
    g = GROUPS[group]
    off = (0.0, 0.0) if g["correction"] else (x_mm, y_mm)
    smooth = g["trajectory"] == "minjerk"
    return lab.EpisodeSpec(
        pad=lab.G1_MEASURED if g["geom"] == "V20" else lab.G0_ORIGINAL,
        friction=friction,
        centering_angle_deg=20.0 if g["geom"] == "V20" else None,
        grasp_offset=(off[0] / 1000.0, off[1] / 1000.0, 0.0),
        lift_profile="minjerk" if smooth else "step",
        transport_profile="minjerk" if smooth else "step",
        lift_s=1.2, transport_s=1.05,
    )


def protocol(n: int) -> dict:
    payload = {
        "task": "GSH-20261208-G1",
        "protocol_version": "gsh-g1-confirmatory-2",
        "supersedes_nothing": True,
        "reason_for_block_2": (
            "Block 1 registered B7 (oracle pre-grasp centering) and never "
            "registered the deployable G0+minimum-jerk configuration, so its "
            "selection rule could only return a non-deployable group. Block 2 "
            "registers the deployable candidates on a disjoint scenario set. "
            "Block 1 results are not re-used for selection here."
        ),
        "groups": GROUPS,
        "scenarios": {
            "x_mm": list(HELD2_X_MM), "y_mm": list(HELD2_Y_MM),
            "friction": list(HELD2_FRICTION), "n": n,
        },
        "primary_metric": "transport_final_translation_error_mm",
        "success_threshold_mm": 0.4,
        "selection_rule": (
            "Among groups with grasp success >= 0.90 on this scenario set and "
            "that do not use simulator ground truth for the grasp pose, choose "
            "the lowest median transport error; break ties by the lower mean "
            "peak end-effector speed."
        ),
        "deployability_filter": "groups with correction=True are excluded from selection",
        "statistics_plan": (
            "Paired differences per scenario against B0; n, mean, median, sd, "
            "IQR, bootstrap 95% CI of the median, Cliff's delta; failures "
            "reported as a separate rate."
        ),
        "replication_note": (
            "Deterministic engine: one run per scenario; the scenario is the "
            "independent unit and repeated runs are not independent samples."
        ),
    }
    payload["protocol_sha256"] = hashlib.sha256(
        json.dumps(payload, sort_keys=True).encode()).hexdigest()
    return payload


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "H2_confirmatory_block2")
    results = {"manifest": lab.environment_manifest({
        "task": "GSH-20261208-G1",
        "workstreams": ["H1", "H3", "H5", "H8"],
        "block": 2,
    })}

    n = len(GROUPS) * len(HELD2_X_MM) * len(HELD2_Y_MM) * len(HELD2_FRICTION)
    proto = protocol(n)
    rd.write("H2_protocol.json", proto)
    results["protocol"] = proto
    print(f"== protocol v2 written first: sha256={proto['protocol_sha256'][:16]} n={n}")

    rows = []
    for g in GROUPS:
        for f in HELD2_FRICTION:
            for x in HELD2_X_MM:
                for y in HELD2_Y_MM:
                    spec = _spec(g, x, y, f)
                    res, _ = lab.run_episode(spec, rd.path)
                    t = res["transport"]
                    rows.append({
                        "group": g, "x_mm": x, "y_mm": y, "friction": f,
                        "grasp_present": res["hold"]["grasp_present"],
                        "lift_height_mm": res["lift"]["height_mm"],
                        "transport_error_mm": t["error_mm"],
                        "transport_drift_mm": t["object_drift_mm"],
                        "rotation_drift_deg": t["object_rotation_deg"],
                        "levels": t["levels"],
                        "ee_error_x_mm": t["ee_error_x_mm"],
                        "peak_speed_mm_s": t["motion"].get("peak_speed_mm_s"),
                        "hold_slip_mm": res["hold"]["slip_mm"],
                    })
    results["rows"] = rows

    stats = {}
    base = {(round(r["x_mm"], 6), round(r["y_mm"], 6), round(r["friction"], 6)): r
            for r in rows if r["group"] == "B0_original"}
    rng = np.random.default_rng(20261208)
    for g in GROUPS:
        rs = [r for r in rows if r["group"] == g]
        # Unconditional error statistics: failed grasps stay in the sample.
        ok = [r["transport_error_mm"] for r in rs if r["grasp_present"]]
        arr = np.array([r["transport_error_mm"] for r in rs])
        ok_arr = np.array(ok) if ok else np.array([])
        paired = []
        for r in rs:
            key = (round(r["x_mm"], 6), round(r["y_mm"], 6), round(r["friction"], 6))
            b = base.get(key)
            if b is not None:
                paired.append(r["transport_error_mm"] - b["transport_error_mm"])
        entry = {
            "n_scenarios": len(rs),
            "n_success": len(ok),
            "drop_rate": round(1 - len(ok) / len(rs), 4),
            "mean_mm": round(float(arr.mean()), 4) if len(arr) else None,
            "median_mm": round(float(np.median(arr)), 4) if len(arr) else None,
            "sd_mm": round(float(arr.std(ddof=1)), 4) if len(arr) > 1 else None,
            "iqr_mm": [round(float(np.percentile(arr, 25)), 4),
                       round(float(np.percentile(arr, 75)), 4)] if len(arr) else None,
            "max_mm": round(float(arr.max()), 4) if len(arr) else None,
            "pass_level_D": round(float((arr <= 0.4).mean()), 4) if len(arr) else None,
            "success_only": {
                "mean_mm": round(float(ok_arr.mean()), 4) if len(ok_arr) else None,
                "median_mm": round(float(np.median(ok_arr)), 4) if len(ok_arr) else None,
                "max_mm": round(float(ok_arr.max()), 4) if len(ok_arr) else None,
                "pass_level_D": round(float((ok_arr <= 0.4).mean()), 4) if len(ok_arr) else None,
            },
            "deployable": not GROUPS[g]["correction"],
            "mean_peak_speed": round(float(np.mean(
                [r["peak_speed_mm_s"] or 0.0 for r in rs if r["grasp_present"]])), 4),
        }
        if paired:
            p = np.array(paired)
            boots = [np.median(rng.choice(p, len(p), replace=True)) for _ in range(2000)]
            entry["paired_vs_B0"] = {
                "n_pairs": len(p),
                "median_diff_mm": round(float(np.median(p)), 4),
                "mean_diff_mm": round(float(p.mean()), 4),
                "ci95_median_mm": [round(float(np.percentile(boots, 2.5)), 4),
                                   round(float(np.percentile(boots, 97.5)), 4)],
                "cliffs_delta": round(float((np.sum(p > 0) - np.sum(p < 0)) / len(p)), 4),
            }
        stats[g] = entry
    results["stats"] = stats
    for g, s in stats.items():
        print(f"   {g:26s} grasp={s['n_success']}/{s['n_scenarios']} "
              f"median={s['median_mm']} mean={s['mean_mm']} max={s['max_mm']} "
              f"passD={s['pass_level_D']} deployable={s['deployable']} "
              f"paired={s.get('paired_vs_B0',{}).get('median_diff_mm')}")

    eligible = [g for g, s in stats.items()
                if s["deployable"] and s["n_success"] / s["n_scenarios"] >= 0.90]
    chosen = min(eligible, key=lambda g: (stats[g]["median_mm"] or float("inf"),
                                          stats[g]["mean_peak_speed"])) if eligible else None
    results["selection"] = {"eligible": eligible, "chosen": chosen,
                            "rule": proto["selection_rule"]}
    print(f"== selection rule (deployable only) chose {chosen} from {eligible}")

    # Does the residual equal the initial offset under a rigid grasp? That is the
    # mechanistic claim the smooth configurations rest on.
    b8 = [r for r in rows if r["group"] == "B8_smooth_only" and r["grasp_present"]]
    if b8:
        resid = np.array([r["transport_error_mm"] for r in b8])
        offs = np.array([abs(r["x_mm"]) for r in b8])
        results["residual_vs_offset"] = {
            "n": len(b8),
            "median_abs_offset_mm": round(float(np.median(offs)), 4),
            "median_residual_mm": round(float(np.median(resid)), 4),
            "corr": round(float(np.corrcoef(offs, resid)[0, 1]), 4) if resid.std() > 0 else None,
            "note": "under a rigid grasp the transport residual should track the "
                    "pre-grasp offset, not the motion",
        }

    rd.write("H2_confirmatory.json", results)
    print(f"\nwrote {rd.path/'H2_confirmatory.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
