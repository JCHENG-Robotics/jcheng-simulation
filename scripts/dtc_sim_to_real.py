#!/usr/bin/env python3
"""DTC sim-to-real trajectory tracking check (offline).

Replays the recorded measured joint trajectory of one episode as a
FollowJointTrajectory goal on the simulated arm and compares the simulated
measured joint states with the recorded ones.

This is a trajectory-tracking consistency test, NOT a task replay: the recorded
*state* is used as the command target, because commanding the recorded action
would change the semantics. Offline only; no device.

Usage (plant must already be running on the same domain/partition):
    JCHENG_OCU_REAL_DATASET=<root> python3 scripts/dtc_sim_to_real.py \
      --episode ep_0016 --rate 10 --out evidence/20261207_dtc/sim_to_real_ep0016.json
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import rclpy

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _load_episode(root: Path, episode_id: str) -> tuple[list[float], list[list[float]]]:
    directory = root / "episodes" / episode_id
    times: list[float] = []
    states: list[list[float]] = []
    with (directory / "frames.jsonl").open(encoding="utf-8") as handle:
        for line in handle:
            frame = json.loads(line)
            times.append(int(frame["t_ns"]) / 1e9)
            states.append([float(v) for v in frame["observation"]["state"][:6]])
    return times, states


class Replay(Node):
    def __init__(self, points, goal_time: float) -> None:
        super().__init__("dtc_sim_to_real")
        self.points = points
        self.goal_time = goal_time
        self.samples: list[tuple[float, dict[str, float]]] = []
        self.create_subscription(
            DynamicJointState, "/sim/dynamic_joint_states", self._on_state, 50
        )
        self.client = ActionClient(
            self, FollowJointTrajectory, "/sim/arm_controller/follow_joint_trajectory"
        )

    def _on_state(self, msg: DynamicJointState) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        values: dict[str, float] = {}
        for name, entry in zip(msg.joint_names, msg.interface_values):
            if name in JOINTS and entry.values:
                values[name] = float(entry.values[0])
        if values:
            self.samples.append((stamp, values))

    def send(self) -> bool:
        if not self.client.wait_for_server(timeout_sec=20.0):
            return False
        goal = FollowJointTrajectory.Goal()
        trajectory = JointTrajectory()
        trajectory.joint_names = JOINTS
        for offset, positions in self.points:
            point = JointTrajectoryPoint()
            point.positions = positions
            sec = int(offset)
            point.time_from_start = Duration(
                sec=sec, nanosec=int(round((offset - sec) * 1e9))
            )
            trajectory.points.append(point)
        goal.trajectory = trajectory
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.goal_time + 20.0
        )
        result = result_future.result()
        return result is not None and result.status == 4  # STATUS_SUCCEEDED


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", default=None)
    parser.add_argument("--episode", default="ep_0016")
    parser.add_argument("--rate", type=float, default=10.0)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    root = Path(args.dataset or "")
    if not args.dataset:
        print("--dataset is required", file=sys.stderr)
        return 2
    times, states = _load_episode(root, args.episode)
    start = times[0]
    step = max(1, int(round(30.0 / args.rate)))
    points = []
    recorded = []
    for index in range(0, len(times), step):
        offset = times[index] - start
        points.append((offset, states[index]))
        recorded.append((offset, states[index]))
    goal_time = points[-1][0]

    rclpy.init()
    node = Replay(points, goal_time)
    try:
        accepted = node.send()
        # Let the subscriber drain a little after the result.
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        samples = sorted(node.samples)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not accepted or not samples:
        payload = {
            "task": "DTC-20261206-G1",
            "workstream": "D-sim-to-real",
            "offline_only": True,
            "hardware_access": False,
            "episode": args.episode,
            "goal_accepted": accepted,
            "samples": len(samples),
            "outcome": "FAIL_NO_TRACKING_DATA",
        }
        if args.out:
            Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.out).write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        print(payload)
        return 1

    # Simulated stamps are sim time starting near 0; align by subtracting the
    # first sample's offset from the recorded goal start.
    sim = [(t - samples[0][0], values) for t, values in samples]
    errors: dict[str, list[float]] = {name: [] for name in JOINTS}
    for offset, target in recorded:
        # nearest simulated sample in launch-relative time
        nearest = min(sim, key=lambda item: abs(item[0] - offset))
        for index, name in enumerate(JOINTS):
            if name in nearest[1]:
                errors[name].append(abs(nearest[1][name] - target[index]))

    summary = {}
    for name, values in errors.items():
        if values:
            summary[name] = {
                "mae_rad": round(sum(values) / len(values), 6),
                "max_rad": round(max(values), 6),
                "samples": len(values),
            }
    payload = {
        "task": "DTC-20261206-G1",
        "workstream": "D-sim-to-real",
        "offline_only": True,
        "hardware_access": False,
        "dataset": str(root),
        "episode": args.episode,
        "command": "recorded measured joint states as FollowJointTrajectory targets",
        "goal_accepted": accepted,
        "goal_time_s": round(goal_time, 3),
        "sim_samples": len(samples),
        "recorded_points": len(recorded),
        "per_joint": summary,
        "note": (
            "Trajectory-tracking consistency only; not task success, not contact "
            "validation, not a hardware experiment."
        ),
        "outcome": "PASS_TRACKING_RECORDED" if accepted and summary else "FAIL_TRACKING",
    }
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(json.dumps(payload, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
