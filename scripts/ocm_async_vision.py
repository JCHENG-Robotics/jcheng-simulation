#!/usr/bin/env python3
"""Exercise timestamp coherence on actual historical states of the OCM air approach."""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_dual_view import CANDIDATES, NEW_CASE
from ocm_fixture_reference import WITNESSES, WitnessHandover, witness_pose
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_view_handover import BACKUP, PRIMARY, HandoverCamera


WITNESS = "south_low"
MAX_SKEW_S = 0.050
HISTORY_MS = 1000
CLOCKS_MS = {
    PRIMARY: (25, 0, 15), BACKUP: (32, 7, 20), WITNESS: (40, 13, 10),
}
FAULT_DELAYS_MS = {
    "primary_stale": {PRIMARY: 250},
    "primary_skew": {PRIMARY: 120},
    "witness_stale": {WITNESS: 250},
    "witness_skew": {WITNESS: 120},
    "startup_skew": {WITNESS: 120},
    "both_controls_stale": {PRIMARY: 250, BACKUP: 250},
}
CASES = {
    "center_step": ("nominal", "primary_stale", "witness_stale", "witness_skew",
                    "startup_skew", "both_controls_stale", "future_primary"),
    "y_pos": ("nominal", "primary_stale", "primary_skew"),
    "held_view_xy": ("nominal", "primary_stale", "witness_skew"),
}


def latest_capture_ms(now_ms, period_ms, phase_ms, delay_ms):
    return (now_ms - delay_ms - phase_ms) // period_ms * period_ms + phase_ms


def coherent_controls(stamps, witness_stamp, active, anchored):
    """Reject noncomparable frames before absolute agreement or motion tests."""
    near = [name for name, stamp in stamps.items() if abs(stamp - witness_stamp) <= MAX_SKEW_S]
    if len(near) == 2 and abs(stamps[near[0]] - stamps[near[1]]) > MAX_SKEW_S:
        near = [active] if active in near else near[:1]
    if not anchored and len(near) < 2:
        return [], "TIME_COHERENT_DATUM_REQUIRED"
    if not near:
        return [], "TIME_COHERENT_CONTROL_UNAVAILABLE"
    return near, None


class CaptureHistory:
    """Retain integration states and render only causally delivered snapshots."""

    def __init__(self, plant):
        self.mj, self.model = plant.mj, plant.model
        self.clone = self.mj.MjData(self.model)
        self.signature = self.mj.mjtState.mjSTATE_INTEGRATION
        self.size = self.mj.mj_stateSize(self.model, self.signature)
        self.states = {}

    def capture(self, state):
        tick = round(1000 * state.time)
        row = np.empty(self.size)
        self.mj.mj_getState(self.model, state, row, self.signature)
        self.states[tick] = (float(state.time), row)
        self.states.pop(tick - HISTORY_MS, None)

    def restore(self, tick):
        _, row = self.states[tick]
        self.mj.mj_setState(self.model, self.clone, row, self.signature)
        self.mj.mj_forward(self.model, self.clone)
        return self.clone

    def frame(self, view, now, delay_override, timestamp_shift_s):
        period, phase, normal_delay = CLOCKS_MS[view]
        delay = normal_delay if delay_override is None else delay_override
        tick = latest_capture_ms(round(1000 * now), period, phase, delay)
        if tick not in self.states:
            return None, {"issue": "CAPTURE_UNAVAILABLE"}
        captured, _ = self.states[tick]
        reported = captured + timestamp_shift_s
        trace = {"physical_capture_s": captured, "reported_capture_s": reported,
                 "delivery_s": captured + delay / 1000, "age_s": now - reported}
        issue = ocm.data_quality({"valid": True, "age_s": trace["age_s"], "uncertainty_m": 0.0})
        if issue is not None:
            return None, {**trace, "issue": issue}
        return self.restore(tick), {**trace, "issue": None}


class AsyncCamera(HandoverCamera):
    def __init__(self, plant, profile, history):
        super().__init__(plant, "clean")
        self.profile = profile
        self.history = history
        self.flange_id = plant.ids["link6"]
        self.witness_transform = ocm.calibration(*WITNESSES[WITNESS])[0]
        self.policy = WitnessHandover()

    def timing_fault_enabled(self, now):
        return self.profile == "startup_skew" or (self.fault_at is not None and now >= self.fault_at)

    def read_frame(self, view, now, delays, stamp_bias):
        return self.history.frame(view, now, delays.get(view), stamp_bias)

    def select_controls(self, estimates, frames):
        stamps = {view: frames[view]["reported_capture_s"] for view in estimates}
        witness_stamp = frames[WITNESS]["reported_capture_s"]
        return coherent_controls(stamps, witness_stamp, self.policy.active, self.policy.anchor is not None)

    def observe(self, state, fault, snapshot=None):
        if not self.enabled:
            return super().observe(state, fault, snapshot)
        now = float(state.time)
        injected = self.timing_fault_enabled(now)
        delays = FAULT_DELAYS_MS.get(self.profile, {}) if injected else {}
        metadata, frames, estimates, flange = {}, {}, {}, {}
        reference = None
        for view in CLOCKS_MS:
            stamp_bias = 0.120 if injected and self.profile == "future_primary" and view == PRIMARY else 0.0
            sampled, trace = self.read_frame(view, now, delays, stamp_bias)
            frames[view] = trace
            if sampled is None:
                continue
            if view == WITNESS:
                reference, info = witness_pose(self, sampled, view, self.witness_transform)
                trace["issue"] = info.get("reason")
                continue
            poses, meta = ocm.Camera.observe(self, sampled, fault, require_common_view=True,
                                             calibration={view: self.air_views[view]})
            trace["issue"] = ocm.data_quality({**meta, "age_s": trace["age_s"]})
            if trace["issue"] is None:
                estimates[view], metadata[view] = poses, meta
                flange[view] = ocm.pose(sampled.xmat[self.flange_id].reshape(3, 3),
                                        sampled.xpos[self.flange_id].copy())

        trace = {"async_active": True, "decision_time_s": now, "injected_timing_fault": injected and self.profile != "nominal",
                 "stream_frames": frames, "datum_latched": self.policy.anchor is not None}
        if reference is None:
            return None, {"valid": False, "reason": "WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE", **trace}
        if not estimates:
            return None, {"valid": False, "reason": "CONTROL_FRAMES_UNAVAILABLE", **trace}
        accepted, stop = self.select_controls(estimates, frames)
        trace["coherent_control_views"] = accepted
        if stop is not None:
            return None, {"valid": False, "reason": stop, **trace}
        self.policy.reference = reference
        selected, stop, residuals = self.policy.select({view: estimates[view] for view in accepted})
        trace.update(datum_latched=self.policy.anchor is not None, fixture_datum_residuals=residuals,
                     witness_residuals=self.policy.reference_residuals)
        if stop is not None:
            return None, {"valid": False, "reason": stop, **trace}
        return estimates[selected], {
            **metadata[selected], **trace, "capture_stamp_s": frames[selected]["reported_capture_s"], "flange_at_capture": flange[selected],
        }


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    scenarios = {case.name: case for case in (*ocm.CONFIRM, NEW_CASE)}
    scenario = scenarios[args.case]
    arms = (args.arm,) if args.arm else CASES[args.case]
    extra = {BACKUP: CANDIDATES[BACKUP], WITNESS: WITNESSES[WITNESS]}
    for arm in arms:
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras=extra)
        history = CaptureHistory(plant)
        camera = AsyncCamera(plant, arm, history)
        try:
            result = approach(plant, camera, "descent", on_station=camera.station, on_physics_step=history.capture)
        finally:
            camera.close()
        ocm.as_json(args.out / f"{arm}.json", {
            "arm": arm, "scenario": asdict(scenario), "physics_sha256": plant.physics_sha,
            "scene_sha256": plant.scene_sha, "model_sha256": plant.model_sha,
            "mesh_sha256": plant.mesh_sha, "mapping_sha256": plant.mapping_sha, "result": result,
        })
        print(f"{args.case}/{arm}: {result['terminal']}, {len(result['windows'])} windows, "
              f"minimum {result['minimum_physics_gap_mm']:.3f} mm", flush=True)
    ocm.as_json(args.out / "manifest.json", {
        "campaign": "ocm-asynchronous-rgbd-approach", "case": args.case, "arms": arms,
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                text=True).strip(),
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py",
                                       "ocm_fixture_reference.py", "ocm_async_vision.py")},
        "timing": {"max_age_s": ocm.MAX_AGE_S, "max_cross_camera_skew_s": MAX_SKEW_S,
                   "capture_period_phase_delay_ms": CLOCKS_MS, "fault_delay_ms": FAULT_DELAYS_MS,
                   "time_model": "simulated delivery, rendering from retained integration states"},
        "channels": {"motion": ocm.VISION, "physics_safety": ocm.ORACLE,
                     "insertion_path": False, "hardware_access": False},
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--arm")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.arm is not None and args.arm not in CASES[args.case]:
        parser.error("arm is outside the case's declared experiment")
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
