#!/usr/bin/env python3
"""Compare selection policies on the archived OCM fault replay."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import runpy
import subprocess
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import ocm_mujoco as ocm
from ocm_same_view import POLICIES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--previous-analysis", required=True, type=Path)
    parser.add_argument("--previous-results", required=True, type=Path)
    parser.add_argument("--capture-root", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()

    previous = json.loads(args.previous_results.read_text())
    if ocm.sha(args.previous_analysis.read_bytes()) != previous["script_sha256"]:
        raise ValueError("previous analysis does not match its recorded checksum")
    helper = SimpleNamespace(**runpy.run_path(str(args.previous_analysis)))
    width, height = ocm.RENDER_SIZE
    focal = height / (2 * math.tan(math.radians(ocm.FOVY / 2)))
    intrinsics = ocm.Intrinsics(width, height, focal)
    results = {policy: {name: [] for name, _, _ in helper.FAULTS} for policy in POLICIES}
    expected = {
        name: {(row["case"], row["tick"]): row for row in rows}
        for name, rows in previous["observations"].items()
    }

    for case in ("nominal", *helper.SCENARIOS):
        directory, trial, provenance = helper.verified_inputs(
            args.capture_root, case, previous["source_files"]
        )
        if provenance != previous["input_provenance"][case]:
            raise ValueError(f"capture archive changed for {case}")
        for tick in range(2):
            capture = directory / f"frames/{case}-B3/tick-{tick}"
            frames = {}
            for camera in (helper.SIDE, helper.TOP):
                with np.load(capture / f"{camera}.npz") as arrays:
                    frames[camera] = arrays["rgb"], arrays["depth_m"]
            observation = trial["result"]["observations"][tick]
            truth = trial["trajectory"][observation["state_index"]]
            for fault in helper.FAULTS:
                name, kind, magnitude = fault
                changed = helper.perturb(frames, fault, f"{case}/tick-{tick}")
                calibration_override = {}
                if kind.startswith("top_calibration_bias"):
                    transform, axes = ocm.CALIBRATION[helper.TOP]
                    transform = transform.copy()
                    transform[0, 3] += magnitude
                    calibration_override[helper.TOP] = (transform, axes)
                for policy in POLICIES:
                    source = SimpleNamespace(renderer=helper.ReplayRenderer(changed), intrinsics=intrinsics)
                    with patch.dict(ocm.CALIBRATION, calibration_override):
                        pose, meta = ocm.Camera.observe(
                            source, None, "none", require_common_view=policy == "same_camera"
                        )
                    score = {"case": case, "tick": tick, **helper.score(pose, meta, truth, ocm)}
                    if policy == "independent" and score != expected[name][case, tick]:
                        raise ValueError(f"independent control changed for {case}/tick-{tick}/{name}")
                    if policy == "same_camera" and score["observer_valid"]:
                        if score["tray_view"] != score["slot_view"]:
                            raise ValueError("same-camera policy returned a mixed-camera pose")
                    results[policy][name].append(score)

    payload = {
        "source_revision": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                   text=True).strip(),
        "source_sha256": {
            name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
            for name in ("ocm_mujoco.py", "ocm_same_view.py", "ocm_same_view_replay.py")
        },
        "previous_results_sha256": ocm.sha(args.previous_results.read_bytes()),
        "previous_analysis_sha256": previous["script_sha256"],
        "input_provenance": previous["input_provenance"],
        "summary": {policy: {name: helper.summarize(rows) for name, rows in faults.items()}
                    for policy, faults in results.items()},
        "observations": results,
    }
    with args.out.open("x") as output:
        json.dump(payload, output, sort_keys=True, indent=2, allow_nan=False)
        output.write("\n")


if __name__ == "__main__":
    main()
