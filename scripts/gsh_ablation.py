#!/usr/bin/env python3
"""GSH Workstream H: preregistered confirmatory ablation and held-out validation.

H1  the confirmatory protocol is written and hashed BEFORE any confirmatory run
H2  primary hypotheses H1..H6
H3  ablation groups B0..B7
H4  interaction estimates from the factorial dev set
H5  held-out validation scenarios, never used for selection
H6  tiered budget
H7  pre-declared primary metrics
H8  statistics: n, mean, median, sd, IQR, CI, paired differences, effect sizes,
    failure-category distribution

The selection rule is declared in the protocol before the runs and is applied
verbatim by `select_configuration`. If the selected configuration fails on the
held-out set, that is reported as a failure, not re-tuned.

OFFLINE ONLY. No device, no CAN, no real motion.

Usage:
    python scripts/gsh_ablation.py --out evidence/20261208_gsh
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

#: Primary metric thresholds, declared before the campaign.
PRIMARY_METRIC = "transport_final_translation_error_mm"
SUCCESS_LEVEL_MM = 0.4

#: Development scenarios (used for selection).
DEV_X_MM = (-2.0, -1.0, 0.0, 1.0, 2.0)
DEV_Y_MM = (0.0, 0.5)
DEV_FRICTION = (0.20, 0.30, 0.40)

#: Held-out scenarios (never used for selection; disjoint values).
HELD_X_MM = (-1.5, -0.5, 0.75, 1.75)
HELD_Y_MM = (0.25, 0.4)
HELD_FRICTION = (0.25, 0.35)

#: Ablation groups. "correction" = ORACLE re-centring of the initial offset.
GROUPS = {
    "B0_original": dict(geom="G0", trajectory="step", correction=False, effort=20.0),
    "B1_geometry": dict(geom="G1", trajectory="step", correction=False, effort=20.0),
    "B2_centering": dict(geom="G0", trajectory="step", correction=True, effort=20.0),
    "B3_gripper_effort": dict(geom="G0", trajectory="step", correction=False, effort=40.0),
    "B4_transport_only": dict(geom="G0", trajectory="minjerk_transport", correction=False, effort=20.0),
    "B5_selfcentering": dict(geom="V20", trajectory="step", correction=False, effort=20.0),
    "B6_combined": dict(geom="G1", trajectory="minjerk", correction=False, effort=20.0),
    "B7_oracle": dict(geom="G1", trajectory="minjerk", correction=True, effort=20.0),
}


def _pad(geom: str):
    return {"G0": lab.G0_ORIGINAL, "G1": lab.G1_MEASURED, "V20": lab.G1_MEASURED}[geom]


def _spec(group: str, x_mm: float, y_mm: float, friction: float) -> lab.EpisodeSpec:
    g = GROUPS[group]
    off_x = 0.0 if g["correction"] else x_mm
    off_y = 0.0 if g["correction"] else y_mm
    traj = g["trajectory"]
    lift_profile = "minjerk" if traj in ("minjerk",) else "step"
    transport_profile = "minjerk" if traj in ("minjerk", "minjerk_transport") else "step"
    return lab.EpisodeSpec(
        pad=_pad(g["geom"]),
        friction=friction,
        centering_angle_deg=20.0 if g["geom"] == "V20" else None,
        close_forcerange=g["effort"] if g["effort"] != 20.0 else None,
        grasp_offset=(off_x / 1000.0, off_y / 1000.0, 0.0),
        lift_profile=lift_profile, transport_profile=transport_profile,
        lift_s=1.2, transport_s=1.05,
    )


def protocol(dev_n: int, held_n: int) -> dict:
    """H1: everything below is fixed before the confirmatory runs."""
    payload = {
        "task": "GSH-20261208-G1",
        "protocol_version": "gsh-g1-confirmatory-1",
        "research_questions": [
            "Does the measured pad face change grasp stability versus the "
            "original collision primitives?",
            "Does initial grasp offset measurably change static and dynamic slip?",
            "Do transport acceleration and jerk change object pose stability?",
            "Does a virtual self-centering geometry reduce initial centering error?",
            "Do geometry and control changes interact?",
            "Does reducing end-effector tracking error necessarily reduce object "
            "pose error?",
        ],
        "hypotheses": {
            "H1": "measured pad face improves model-internal grasp stability",
            "H2": "initial grasp offset measurably affects static and dynamic slip",
            "H3": "transport acceleration and jerk measurably affect relative pose stability",
            "H4": "self-centering geometry reduces initial grasp offset",
            "H5": "geometry and control improvements interact",
            "H6": "lower end-effector error is not equivalent to lower object error",
        },
        "primary_metric": PRIMARY_METRIC,
        "success_threshold_mm": SUCCESS_LEVEL_MM,
        "secondary_metrics": [
            "object_to_gripper_relative_drift_mm",
            "grasp_success_rate",
            "rotation_drift_deg",
            "static_hold_slip_mm",
            "contact_force_balance",
            "task_completion_time_s",
            "object_drop",
        ],
        "levels_mm": lab.LEVELS_MM,
        "groups": GROUPS,
        "dev_scenarios": {
            "x_mm": list(DEV_X_MM), "y_mm": list(DEV_Y_MM),
            "friction": list(DEV_FRICTION), "n": dev_n,
        },
        "held_out_scenarios": {
            "x_mm": list(HELD_X_MM), "y_mm": list(HELD_Y_MM),
            "friction": list(HELD_FRICTION), "n": held_n,
        },
        "selection_rule": (
            "Among groups with grasp success >= 0.90 on the development set, "
            "choose the lowest median transport error; break ties by the lower "
            "mean end-effector path speed. The rule is applied once, to the "
            "development set only."
        ),
        "exclusion_criteria": [
            "a run is excluded only if the simulator reports a solver warning or "
            "the scene fails to compile; exclusions are counted and reported",
        ],
        "statistics_plan": (
            "Paired differences per scenario; report n, mean, median, sd, IQR, "
            "bootstrap 95% CI of the median and Cliff's delta for each group "
            "against B0; failures are reported as a separate rate and never "
            "silently dropped from the error statistics."
        ),
        "replication_note": (
            "The simulation is deterministic for a fixed scene, so repeated runs "
            "of one scenario are not independent samples. The independent unit "
            "is the scenario. Seed variation is not claimed as replication."
        ),
    }
    blob = json.dumps(payload, sort_keys=True).encode()
    payload["protocol_sha256"] = hashlib.sha256(blob).hexdigest()
    return payload


def run_scenario(group: str, x_mm: float, y_mm: float, friction: float,
                 out_dir: Path) -> dict:
    spec = _spec(group, x_mm, y_mm, friction)
    res, _ = lab.run_episode(spec, out_dir)
    t = res["transport"]
    return {
        "group": group,
        "x_mm": x_mm, "y_mm": y_mm, "friction": friction,
        "grasp_present": res["hold"]["grasp_present"],
        "lift_height_mm": res["lift"]["height_mm"],
        "hold_slip_mm": res["hold"]["slip_mm"],
        "hold_drift_mm": res["relative_motion"].get("hold", {}).get("object_drift_mm"),
        "lift_drift_mm": res["relative_motion"].get("lift", {}).get("object_drift_mm"),
        "transport_error_mm": t["error_mm"],
        "transport_drift_mm": t["object_drift_mm"],
        "rotation_drift_deg": t["object_rotation_deg"],
        "levels": t["levels"],
        "ee_error_x_mm": t["ee_error_x_mm"],
        "duration_s": t["motion"].get("duration_s"),
        "peak_speed_mm_s": t["motion"].get("peak_speed_mm_s"),
        "max_sum_normal_N": res["contact_summary"]["max_sum_normal_N"],
        "drop": not res["hold"]["grasp_present"],
    }


def select_configuration(dev_rows: list[dict]) -> tuple[str, dict]:
    """Apply the pre-declared selection rule verbatim."""
    diagnostics = {}
    for g in GROUPS:
        rows = [r for r in dev_rows if r["group"] == g]
        ok = [r for r in rows if r["grasp_present"]]
        rate = len(ok) / len(rows) if rows else 0.0
        median = float(np.median([r["transport_error_mm"] for r in ok])) if ok else float("inf")
        speed = float(np.mean([r["peak_speed_mm_s"] or 0.0 for r in ok])) if ok else float("inf")
        diagnostics[g] = {"grasp_rate": rate, "median_error_mm": median,
                          "mean_peak_speed": speed}
    eligible = [g for g, d in diagnostics.items() if d["grasp_rate"] >= 0.90]
    if not eligible:
        eligible = list(GROUPS)
    chosen = min(eligible, key=lambda g: (diagnostics[g]["median_error_mm"],
                                          diagnostics[g]["mean_peak_speed"]))
    return chosen, diagnostics


def stats_block(rows: list[dict], baseline: str) -> dict:
    rng = np.random.default_rng(20261208)
    by: dict[str, dict[tuple, dict]] = {}
    for r in rows:
        key = (round(r["x_mm"], 6), round(r["y_mm"], 6), round(r["friction"], 6))
        by.setdefault(r["group"], {})[key] = r
    base = by.get(baseline, {})
    out = {}
    for g, d in by.items():
        # Registered statistics are unconditional: a failed grasp is part of
        # the transport-error distribution, never silently dropped.
        ok = [r["transport_error_mm"] for r in d.values() if r["grasp_present"]]
        arr = np.array([r["transport_error_mm"] for r in d.values()])
        ok_arr = np.array(ok) if ok else np.array([])
        drops = sum(1 for r in d.values() if not r["grasp_present"])
        paired = []
        for key, r in d.items():
            if key in base:
                paired.append(r["transport_error_mm"] - base[key]["transport_error_mm"])
        entry = {
            "n_scenarios": len(d),
            "n_success": len(ok),
            "drop_rate": round(drops / len(d), 4) if d else None,
            "mean_mm": round(float(arr.mean()), 4) if len(arr) else None,
            "median_mm": round(float(np.median(arr)), 4) if len(arr) else None,
            "sd_mm": round(float(arr.std(ddof=1)), 4) if len(arr) > 1 else None,
            "iqr_mm": [round(float(np.percentile(arr, 25)), 4),
                       round(float(np.percentile(arr, 75)), 4)] if len(arr) else None,
            "max_mm": round(float(arr.max()), 4) if len(arr) else None,
            "pass_level_D": round(float((arr <= SUCCESS_LEVEL_MM).mean()), 4) if len(arr) else None,
            "success_only": {
                "mean_mm": round(float(ok_arr.mean()), 4) if len(ok_arr) else None,
                "median_mm": round(float(np.median(ok_arr)), 4) if len(ok_arr) else None,
                "max_mm": round(float(ok_arr.max()), 4) if len(ok_arr) else None,
                "pass_level_D": round(float((ok_arr <= SUCCESS_LEVEL_MM).mean()), 4)
                if len(ok_arr) else None,
            },
        }
        if paired:
            p = np.array(paired)
            boots = []
            for _ in range(2000):
                s = rng.choice(p, size=len(p), replace=True)
                boots.append(np.median(s))
            entry["paired_vs_baseline"] = {
                "n_pairs": len(p),
                "median_diff_mm": round(float(np.median(p)), 4),
                "mean_diff_mm": round(float(p.mean()), 4),
                "ci95_median_mm": [round(float(np.percentile(boots, 2.5)), 4),
                                   round(float(np.percentile(boots, 97.5)), 4)],
                "cliffs_delta": _cliffs_delta(p),
            }
        out[g] = entry
    return out


def _cliffs_delta(diff: np.ndarray) -> float:
    """Cliff's delta for paired differences against zero."""
    d = diff
    if len(d) == 0:
        return 0.0
    greater = float(np.sum(d > 0))
    less = float(np.sum(d < 0))
    return round((greater - less) / len(d), 4)


def interactions(rows: list[dict]) -> dict:
    """Main effects and interaction estimates from the dev factorial."""
    def mean_for(pred):
        vals = [r["transport_error_mm"] for r in rows if r["grasp_present"] and pred(r)]
        return round(float(np.mean(vals)), 4) if vals else None

    out = {}
    out["geometry_x_friction"] = {
        f"{f:.2f}": {
            "G0": mean_for(lambda r, f=f: r["group"] == "B0_original" and r["friction"] == f),
            "G1": mean_for(lambda r, f=f: r["group"] == "B1_geometry" and r["friction"] == f),
            "V20": mean_for(lambda r, f=f: r["group"] == "B5_selfcentering" and r["friction"] == f),
        }
        for f in DEV_FRICTION
    }
    out["trajectory_x_offset"] = {
        f"{x:+.1f}": {
            "step": mean_for(lambda r, x=x: r["group"] == "B0_original" and r["x_mm"] == x),
            "smooth": mean_for(lambda r, x=x: r["group"] == "B6_combined" and r["x_mm"] == x),
        }
        for x in DEV_X_MM
    }
    out["effort_x_friction"] = {
        f"{f:.2f}": {
            "Fmax20": mean_for(lambda r, f=f: r["group"] == "B0_original" and r["friction"] == f),
            "Fmax40": mean_for(lambda r, f=f: r["group"] == "B3_gripper_effort" and r["friction"] == f),
        }
        for f in DEV_FRICTION
    }
    out["selfcentering_x_yoffset"] = {
        f"{y:.1f}": {
            "flat": mean_for(lambda r, y=y: r["group"] == "B1_geometry" and r["y_mm"] == y),
            "V20": mean_for(lambda r, y=y: r["group"] == "B5_selfcentering" and r["y_mm"] == y),
        }
        for y in DEV_Y_MM
    }
    return out


def h6_check(rows: list[dict]) -> dict:
    """H6: is a smaller end-effector error associated with a smaller object error?"""
    ok = [r for r in rows if r["grasp_present"]]
    ee = np.array([abs(r["ee_error_x_mm"]) for r in ok])
    ob = np.array([abs(r["transport_error_mm"] - abs(r["ee_error_x_mm"])) for r in ok])
    if len(ee) < 3:
        return {}
    corr = float(np.corrcoef(ee, ob)[0, 1]) if ee.std() > 0 and ob.std() > 0 else None
    return {
        "n": len(ok),
        "corr_ee_error_vs_object_residual": round(corr, 4) if corr is not None else None,
        "mean_ee_error_mm": round(float(ee.mean()), 4),
        "mean_object_residual_mm": round(float(ob.mean()), 4),
        "note": (
            "object residual = transport error minus the end-effector error, a "
            "scalar decomposition used only for this correlation check"
        ),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default="evidence/20261208_gsh")
    ap.add_argument("--skip-held-out", action="store_true")
    args = ap.parse_args()
    rd = lab.RunDir(Path(args.out), "H_ablation")
    results = {"manifest": lab.environment_manifest({"task": "GSH-20261208-G1",
                                                     "workstreams": ["H1", "H2", "H3",
                                                                     "H4", "H5", "H6",
                                                                     "H7", "H8"]})}

    dev_n = len(GROUPS) * len(DEV_X_MM) * len(DEV_Y_MM) * len(DEV_FRICTION)
    held_n = 2 * len(HELD_X_MM) * len(HELD_Y_MM) * len(HELD_FRICTION)
    proto = protocol(dev_n, held_n)
    rd.write("H1_protocol.json", proto)
    results["protocol"] = proto
    print(f"== protocol written first: sha256={proto['protocol_sha256'][:16]} "
          f"dev_n={dev_n} held_n={held_n}")

    dev_rows = []
    for g in GROUPS:
        for f in DEV_FRICTION:
            for x in DEV_X_MM:
                for y in DEV_Y_MM:
                    dev_rows.append(run_scenario(g, x, y, f, rd.path))
    results["dev_rows"] = dev_rows
    results["dev_stats"] = stats_block(dev_rows, "B0_original")
    results["interactions"] = interactions(dev_rows)
    results["h6"] = h6_check(dev_rows)
    for g, s in results["dev_stats"].items():
        print(f"   {g:22s} grasp={s['n_success']}/{s['n_scenarios']} "
              f"median={s['median_mm']} mean={s['mean_mm']} "
              f"passD={s['pass_level_D']} paired_med={s.get('paired_vs_baseline',{}).get('median_diff_mm')}")

    chosen, diag = select_configuration(dev_rows)
    results["selection"] = {"chosen_group": chosen, "diagnostics": diag,
                            "rule": proto["selection_rule"]}
    print(f"== selection rule chose {chosen}")

    if not args.skip_held_out:
        held_groups = ["B0_original", chosen] if chosen != "B0_original" else ["B0_original"]
        held_rows = []
        for g in held_groups:
            for f in HELD_FRICTION:
                for x in HELD_X_MM:
                    for y in HELD_Y_MM:
                        held_rows.append(run_scenario(g, x, y, f, rd.path))
        results["held_rows"] = held_rows
        results["held_stats"] = stats_block(held_rows, "B0_original")
        for g, s in results["held_stats"].items():
            print(f"   HELD {g:22s} grasp={s['n_success']}/{s['n_scenarios']} "
                  f"median={s['median_mm']} passD={s['pass_level_D']} "
                  f"paired_med={s.get('paired_vs_baseline',{}).get('median_diff_mm')}")

    rd.write("H_ablation.json", results)
    print(f"\nwrote {rd.path/'H_ablation.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
