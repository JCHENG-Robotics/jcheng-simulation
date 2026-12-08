#!/usr/bin/env python3
"""Bound RGB-D capture times under independently clocked and queued MuJoCo inputs."""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import math
from pathlib import Path
import subprocess

import numpy as np

import ocm_mujoco as ocm
from ocm_async_vision import AsyncCamera, CLOCKS_MS, CaptureHistory, HISTORY_MS, MAX_SKEW_S, WITNESS
from ocm_dual_view import CANDIDATES, NEW_CASE
from ocm_fixture_reference import WITNESSES
from ocm_preinsert_approach import SOURCE_FILES, approach
from ocm_view_handover import BACKUP, PRIMARY


DRIFT_BOUND = 250e-6
MAX_RTT_S = 0.020
SYNC_TTL_S = 0.80
EPSILON = 1e-9
QUEUE_JITTER_MS = (0, 3, 1, 4)
CLOCK_MODEL = {
    PRIMARY: (0.085, 140, 2, 6),
    BACKUP: (-0.070, -180, 7, 3),
    WITNESS: (0.035, 90, 3, 9),
}
CASES = {
    "center_step": ("mapped", "raw_local", "primary_jump", "witness_jump",
                    "witness_sync_loss", "queue_primary", "reordered"),
    "y_pos": ("mapped", "queue_primary", "witness_jump"),
    "held_view_xy": ("mapped", "primary_jump", "witness_sync_loss"),
}


@dataclass(frozen=True)
class TimeInterval:
    earliest: float
    latest: float

    def grow(self, seconds):
        return TimeInterval(self.earliest - seconds, self.latest + seconds)


class ClockBounds:
    """Track offset in controller time from bounded, potentially asymmetric exchanges."""

    def __init__(self):
        self.offset = None
        self.last_receive_s = None
        self.faulted = False

    def sync(self, sent_s, received_s, sensor_reply_s):
        rtt = received_s - sent_s
        if self.faulted:
            return "CLOCK_OFFSET_DISCONTINUITY"
        if not math.isfinite(sensor_reply_s) or not 0.0 < rtt <= MAX_RTT_S:
            return "CLOCK_SYNC_RTT_OVER_BUDGET"
        observed = TimeInterval(sensor_reply_s - received_s, sensor_reply_s - sent_s).grow(DRIFT_BOUND * rtt)
        if self.offset is not None:
            elapsed = received_s - self.last_receive_s
            if elapsed <= 0:
                return "CLOCK_SYNC_OUT_OF_ORDER"
            # A gap beyond the certificate lifetime forces fresh establishment.
            if elapsed <= SYNC_TTL_S:
                predicted = self.offset.grow(DRIFT_BOUND * elapsed)
                observed = TimeInterval(max(observed.earliest, predicted.earliest),
                                        min(observed.latest, predicted.latest))
                if observed.earliest > observed.latest:
                    self.faulted = True
                    return "CLOCK_OFFSET_DISCONTINUITY"
        self.offset, self.last_receive_s = observed, received_s
        return None

    def capture_interval(self, sensor_stamp_s, arrival_s, now):
        if self.faulted:
            return None, "CLOCK_OFFSET_DISCONTINUITY"
        if self.offset is None or now - self.last_receive_s > SYNC_TTL_S:
            return None, "CLOCK_SYNC_EXPIRED"
        age = now - self.last_receive_s
        # Capture and the last received sync reply can be on either side of each other.
        offset = self.offset.grow(DRIFT_BOUND * max(age, HISTORY_MS / 1000))
        return causal_interval(sensor_stamp_s, arrival_s, now, offset)


def causal_interval(sensor_stamp_s, arrival_s, now, offset):
    earliest = sensor_stamp_s - offset.latest
    latest = min(sensor_stamp_s - offset.earliest, arrival_s)
    if arrival_s > now + EPSILON or earliest > latest + EPSILON:
        return None, "CAPTURE_OUTSIDE_DELIVERY_BOUND"
    if now - earliest > ocm.MAX_AGE_S:
        return None, "STALE_OBSERVATION"
    return TimeInterval(min(earliest, latest), latest), None


def intervals_span(intervals):
    return max(i.latest for i in intervals) - min(i.earliest for i in intervals)


def coherent_intervals(controls, witness, active, anchored):
    near = [view for view, interval in controls.items()
            if intervals_span((interval, witness)) <= MAX_SKEW_S + EPSILON]
    if len(near) == 2 and intervals_span((witness, *(controls[name] for name in near))) > MAX_SKEW_S + EPSILON:
        near = [active] if active in near else near[:1]
    if not anchored and len(near) < 2:
        return [], "TIME_COHERENT_DATUM_REQUIRED"
    if not near:
        return [], "TIME_COHERENT_CONTROL_UNAVAILABLE"
    return near, None


class ClockCamera(AsyncCamera):
    def __init__(self, plant, profile, history):
        super().__init__(plant, "nominal" if profile == "mapped" else profile, history)
        self.clock_profile = profile
        self.clock_bounds = {name: ClockBounds() for name in CLOCK_MODEL}

    def timing_fault_enabled(self, now):
        return self.clock_profile == "raw_local" or super().timing_fault_enabled(now)

    def sensor_time(self, view, t):
        offset, ppm, _, _ = CLOCK_MODEL[view]
        jumped = (view == PRIMARY and self.clock_profile == "primary_jump"
                  or view == WITNESS and self.clock_profile == "witness_jump")
        step = 0.100 if jumped and self.fault_at is not None and t >= self.fault_at else 0.0
        return t + offset + t * ppm / 1e6 + step

    def delivered_packets(self, view, now):
        period, phase, base = CLOCKS_MS[view]
        tick = round(1000 * now)
        newest = (tick - phase) // period
        delivered = []
        for sequence in range(newest, newest - HISTORY_MS // period, -1):
            capture_ms = phase + sequence * period
            if capture_ms not in self.history.states:
                continue
            capture_s, _ = self.history.states[capture_ms]
            delay_ms = base + QUEUE_JITTER_MS[sequence % len(QUEUE_JITTER_MS)]
            if self.fault_at is not None and capture_s >= self.fault_at and view == PRIMARY:
                if self.clock_profile == "queue_primary":
                    delay_ms += 250
                elif self.clock_profile == "reordered" and sequence % 5 == 0:
                    delay_ms += 64
            arrival = capture_s + delay_ms / 1000
            if arrival <= now + EPSILON:
                delivered.append((capture_ms, capture_s, arrival))
        return delivered

    def sync_view(self, view, now):
        bounds = self.clock_bounds[view]
        if self.clock_profile == "raw_local":
            return None
        if self.clock_profile == "witness_sync_loss" and view == WITNESS and self.timing_fault_enabled(now):
            return {"issue": "CLOCK_SYNC_PACKET_LOST"}
        _, _, outbound_ms, inbound_ms = CLOCK_MODEL[view]
        received_s = now - 0.001
        sent_s = received_s - (outbound_ms + inbound_ms) / 1000
        reply_s = self.sensor_time(view, sent_s + outbound_ms / 1000)
        issue = bounds.sync(sent_s, received_s, reply_s)
        return {"sent_s": sent_s, "received_s": received_s, "sensor_reply_s": reply_s, "issue": issue}

    def read_frame(self, view, now, delays, stamp_bias):
        sync = self.sync_view(view, now)
        packets = self.delivered_packets(view, now)
        if not packets:
            return None, {"sync": sync, "issue": "CAPTURE_UNAVAILABLE"}
        tick, captured, arrival = packets[0]  # The order is capture sequence, even on arrival inversion.
        last_arrived = max(packets, key=lambda packet: packet[2])
        local_stamp = self.sensor_time(view, captured)
        mapper = self.clock_bounds[view]
        if self.clock_profile == "raw_local":
            interval, issue = causal_interval(local_stamp, arrival, now, TimeInterval(0.0, 0.0))
        else:
            interval, issue = mapper.capture_interval(local_stamp, arrival, now)
        trace = {
            "sync": sync, "device_capture_s": local_stamp, "physical_capture_s": captured, "delivery_s": arrival,
            "issue": issue, "clock_offset_s": asdict(mapper.offset) if mapper.offset is not None else None,
            "sync_age_s": now - mapper.last_receive_s if mapper.last_receive_s is not None else None,
            "selected_capture_sequence_ms": tick,
            "last_arrival_capture_sequence_ms": last_arrived[0],
            "last_arrival_s": last_arrived[2],
            "older_packet_arrived_later": last_arrived[2] > arrival + EPSILON,
        }
        if interval is None:
            return None, trace
        midpoint = (interval.earliest + interval.latest) / 2
        trace.update(capture_interval=asdict(interval), reported_capture_s=midpoint, age_s=now - midpoint)
        return self.history.restore(tick), trace

    def select_controls(self, estimates, frames):
        controls = {view: TimeInterval(**frames[view]["capture_interval"]) for view in estimates}
        witness = TimeInterval(**frames[WITNESS]["capture_interval"])
        return coherent_intervals(controls, witness, self.policy.active, self.policy.anchor is not None)


def run(args, mujoco):
    args.out.mkdir(parents=True, exist_ok=False)
    scenarios = {case.name: case for case in (*ocm.CONFIRM, NEW_CASE)}
    scenario = scenarios[args.case]
    arms = (args.arm,) if args.arm is not None else CASES[args.case]
    extra = {BACKUP: CANDIDATES[BACKUP], WITNESS: WITNESSES[WITNESS]}
    for arm in arms:
        plant = ocm.Plant(mujoco, ocm.base_model_path(), scenario, extra_cameras=extra)
        history = CaptureHistory(plant)
        camera = ClockCamera(plant, arm, history)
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
        "campaign": "ocm-device-clock-bounds", "case": args.case, "arms": arms,
        "engine": {"mujoco": mujoco.__version__, "numpy": np.__version__},
        "base_git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ocm.ROOT,
                                                 text=True).strip(),
        "source_sha256": {name: ocm.sha((ocm.ROOT / "scripts" / name).read_bytes())
                          for name in (*SOURCE_FILES, "ocm_dual_view.py", "ocm_view_handover.py",
                                       "ocm_fixture_reference.py", "ocm_async_vision.py", "ocm_clock_bounds.py")},
        "timing": {"model_offset_s_skew_ppm_sync_out_ms_in_ms": CLOCK_MODEL, "queue_jitter_ms": QUEUE_JITTER_MS,
                   "max_drift_ppm": DRIFT_BOUND * 1e6, "max_rtt_s": MAX_RTT_S, "clock_certificate_ttl_s": SYNC_TTL_S,
                   "max_image_age_s": ocm.MAX_AGE_S, "max_image_span_s": MAX_SKEW_S},
        "channels": {"motion": ocm.VISION, "physics_safety": ocm.ORACLE,
                     "hardware_access": False, "insertion_path": False},
        "artifacts": {path.name: ocm.sha(path.read_bytes()) for path in sorted(args.out.glob("*.json"))},
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=CASES, required=True)
    parser.add_argument("--arm")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.arm is not None and args.arm not in CASES[args.case]:
        parser.error("arm is outside case campaign")
    import mujoco
    run(args, mujoco)


if __name__ == "__main__":
    main()
