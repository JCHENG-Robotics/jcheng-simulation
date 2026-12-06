#!/usr/bin/env python3
"""OCU Closure L2 — reproducible headless Gazebo physics evidence.

OFFLINE ONLY. Starts the existing ``jcheng_simulation_robots`` plant on ROS
domain 43 with ``backend:=gz``, waits for the controllers, commands one bounded
joint trajectory and records the measured simulated joint state before/after.

It never opens a device, never joins a non-43 domain and never sends a command
to hardware. A failure to start or to reach the goal is a non-zero exit.

Usage:
    python3 scripts/l2_gazebo_evidence.py --out evidence/.../l2_piper_x.json
    python3 scripts/l2_gazebo_evidence.py --scenario missing-world
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
import uuid

import yaml

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = "43"
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _run(cmd: list[str], timeout: float, env: dict[str, str] | None = None):
    return subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout,
        env=env,
    )


def _sha256(path: Path) -> str:
    return "sha256:" + hashlib.sha256(path.read_bytes()).hexdigest()


def _gazebo_version(env: dict[str, str]) -> str:
    out = _run(["gz", "sim", "--versions"], 20, env)
    return (out.stdout or out.stderr).strip().splitlines()[0] if out.stdout else ""


def _echo_state(env: dict[str, str], topic: str = "/sim/dynamic_joint_states"):
    out = _run(["ros2", "topic", "echo", topic, "--once"], 12, env)
    text = out.stdout.strip()
    if not text:
        return None
    # Drop the leading "A message was lost" notice.
    index = text.find("header:")
    if index > 0:
        text = text[index:]
    # The CLI appends YAML document markers; keep one document.
    text = "\n".join(
        line for line in text.splitlines() if line.strip() not in {"---", "..."}
    ).strip()
    if not text:
        return None
    try:
        message = yaml.safe_load(text)
    except yaml.YAMLError:
        return None
    if not isinstance(message, dict):
        return None
    names = message.get("joint_names") or []
    values = {}
    for name, entry in zip(names, message.get("interface_values") or []):
        pair = entry.get("values") or []
        if len(pair) >= 1:
            values[name] = float(pair[0])
    return values


def _wait_for(lines: list[str], marker: str, deadline_s: float, proc) -> bool:
    end = time.monotonic() + deadline_s
    while time.monotonic() < end:
        if marker in "\n".join(lines):
            return True
        if proc.poll() is not None:
            return marker in "\n".join(lines)
        time.sleep(0.5)
    return False


def run_scene(out_path: Path, scenario: str) -> int:
    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = DOMAIN
    env["GZ_PARTITION"] = f"ocu-l2-{uuid.uuid4().hex[:8]}"
    env.setdefault(
        "JCHENG_ASSET_ROOT", "/home/jerichocheng/.local/share/jcheng/assets"
    )

    launch_cmd = [
        "ros2",
        "launch",
        "jcheng_simulation_robots",
        "robot.launch.py",
        "robot:=piper_x",
        "backend:=gz",
        "headless:=true",
        f"domain_id:={DOMAIN}",
    ]
    if scenario == "missing-world":
        launch_cmd.append("world:=/nonexistent/ocu-closure/missing.sdf")

    evidence: dict = {
        "task": "OCU-20261206-CLOSURE",
        "workstream": "L2",
        "offline_only": True,
        "hardware_access": False,
        "ros_domain": int(DOMAIN),
        "scenario": scenario,
        "gazebo_version": _gazebo_version(env),
        "world": str(
            ROOT
            / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/worlds/piper_x_lab.sdf"
        ),
        "world_sha256": _sha256(
            ROOT
            / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/worlds/piper_x_lab.sdf"
        ),
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }

    if not env.get("JCHENG_ASSET_ROOT"):
        evidence["error"] = "JCHENG_ASSET_ROOT is not set"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
        return 2

    proc = subprocess.Popen(
        launch_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=env,
        start_new_session=True,
    )
    lines: list[str] = []

    def _reader(stream) -> None:
        try:
            for line in stream:
                lines.append(line.rstrip())
        except Exception:
            return

    threading.Thread(
        target=_reader, args=(proc.stdout,), daemon=True
    ).start()

    try:
        ready = _wait_for(lines, "Configured and activated arm_controller", 75, proc)

        log_text = "\n".join(lines)
        evidence["controllers_ready"] = ready
        evidence["entity_created"] = "Entity creation successful" in log_text
        evidence["physics_engine"] = (
            "dartsim" if "gz::physics::dartsim" in log_text else "unknown"
        )
        evidence["world_loaded"] = "Loading SDF world file" in log_text
        evidence["mesh_collision_failures"] = log_text.count("couldn't be created")
        evidence["mesh_collision_unsupported"] = (
            "Mesh construction from an SDF has not been implemented" in log_text
        )
        evidence["wall_deadline_failures"] = log_text.count("wall deadline exceeded")
        evidence["launch_failure_lines"] = [
            line for line in lines if "plant launch failure" in line
        ]

        if scenario == "missing-world":
            evidence["expected_fail_closed"] = proc.poll() is not None
            evidence["outcome"] = (
                "PASS_FAIL_CLOSED" if proc.poll() is not None else "FAIL_OPEN"
            )
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(
                json.dumps(evidence, indent=2) + "\n", encoding="utf-8"
            )
            return 0 if proc.poll() is not None else 1

        if not ready:
            evidence["outcome"] = "FAIL_PLANT_NOT_READY"
            out_path.parent.mkdir(parents=True, exist_ok=True)
            out_path.write_text(
                json.dumps(evidence, indent=2) + "\n", encoding="utf-8"
            )
            return 1

        before = _echo_state(env)
        target = [0.2, 0.3, -0.5, 0.0, 0.0, 0.0]
        goal = (
            "{trajectory: {joint_names: [joint1, joint2, joint3, joint4, "
            "joint5, joint6], points: [{positions: ["
            + ", ".join(str(value) for value in target)
            + "], time_from_start: {sec: 3, nanosec: 0}}]}}"
        )
        action = _run(
            [
                "ros2",
                "action",
                "send_goal",
                "/sim/arm_controller/follow_joint_trajectory",
                "control_msgs/action/FollowJointTrajectory",
                goal,
            ],
            25,
            env,
        )
        after = _echo_state(env)
        evidence["commanded_positions"] = dict(zip(JOINTS, target))
        evidence["measured_before"] = before
        evidence["measured_after"] = after
        evidence["goal_status"] = (
            "SUCCEEDED" if "SUCCEEDED" in action.stdout else "NOT_SUCCEEDED"
        )
        evidence["action_output_tail"] = action.stdout.strip().splitlines()[-3:]

        errors = {}
        if before and after:
            for name in JOINTS:
                if name in before and name in after:
                    errors[name] = round(after[name] - target[JOINTS.index(name)], 6)
        evidence["measured_minus_commanded_rad"] = errors
        moved = bool(
            before
            and after
            and any(
                abs(after.get(name, 0.0) - before.get(name, 0.0)) > 0.05
                for name in JOINTS
            )
        )
        evidence["moved"] = moved
        physics_ok = (
            evidence["world_loaded"]
            and evidence["entity_created"]
            and evidence["physics_engine"] == "dartsim"
            and ready
            and evidence["goal_status"] == "SUCCEEDED"
            and moved
        )
        evidence["outcome"] = "PASS_L2_SUBTASK" if physics_ok else "FAIL_L2_SUBTASK"
        evidence["contact_dynamics_verified"] = False
        evidence["note"] = (
            "Collision meshes fail to load under dartsim, so contact/grasp "
            "behaviour is NOT validated by this run."
        )
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
        return 0 if physics_ok else 1
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except OSError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except OSError:
                pass
        # Kill any gazebo server left behind for this partition.
        _run(["pkill", "-f", "piper_x_lab.sdf"], 8)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=None)
    parser.add_argument(
        "--scenario", choices=["nominal", "missing-world"], default="nominal"
    )
    parser.add_argument(
        "--timeout", type=float, default=0, help="unused, kept for interface stability"
    )
    args = parser.parse_args()
    out = Path(args.out) if args.out else (
        ROOT / "evidence" / "20261206_ocu_closure" / f"l2_{args.scenario}.json"
    )
    return run_scene(out, args.scenario)


if __name__ == "__main__":
    raise SystemExit(main())
