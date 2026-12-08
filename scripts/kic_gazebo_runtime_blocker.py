#!/usr/bin/env python3
"""KIC-20261208-G1.1: reproducibly characterize the Gazebo runtime blocker.

The script starts an isolated Gazebo server, enumerates the exposed services
and topics, and records that no arbitrary joint-state setter is advertised.
It does not set an entity pose and call that joint-state verification.

Usage (ROS Jazzy sourced):
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_gazebo_runtime_blocker.py \
      --sdf /tmp/kic_gazebo/piper_x.sdf \
      --out evidence/20261208_kic_g11/gazebo_runtime_blocker.json
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORK = Path("/tmp/kic_gazebo_runtime_blocker")


def _run(command: list[str], env: dict[str, str], timeout: int = 15) -> dict[str, object]:
    result = subprocess.run(command, capture_output=True, text=True, env=env, timeout=timeout)
    return {
        "command": command,
        "returncode": result.returncode,
        "stdout": result.stdout[-4000:],
        "stderr": result.stderr[-2000:],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdf", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--timeout-s", type=float, default=30.0)
    args = parser.parse_args()
    gz = shutil.which("gz")
    if gz is None:
        print("gz not on PATH; source /opt/ros/jazzy/setup.bash", file=sys.stderr)
        return 2
    sdf = Path(args.sdf).resolve()
    WORK.mkdir(parents=True, exist_ok=True)
    world = WORK / "kic_blocker_world.sdf"
    world.write_text(
        f"""<?xml version="1.0"?>
<sdf version="1.11">
  <world name="kic">
    <gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <include>
      <uri>file://{sdf}</uri>
      <name>piper_x</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>
""",
        encoding="utf-8",
    )
    partition = f"kic-g1.1-gazebo-{os.getpid()}"
    env = dict(os.environ)
    env["GZ_PARTITION"] = partition
    env["GZ_SIM_RESOURCE_PATH"] = str(
        Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
        / "piper_x"
        / "prefix"
        / "share"
    ) + os.pathsep + env.get("GZ_SIM_RESOURCE_PATH", "")
    log_path = WORK / "gazebo.log"
    log = log_path.open("w", encoding="utf-8")
    process = subprocess.Popen([gz, "sim", "-s", "-r", str(world)], stdout=log, stderr=subprocess.STDOUT, env=env)
    observations: dict[str, object] = {}
    try:
        deadline = time.monotonic() + args.timeout_s
        while time.monotonic() < deadline:
            if process.poll() is not None:
                break
            listed = _run([gz, "service", "-l"], env)
            if "/world/kic/set_pose" in str(listed["stdout"]):
                observations["services"] = listed
                break
            time.sleep(0.5)
        observations["topics"] = _run([gz, "topic", "-l"], env)
        observations["set_pose_info"] = _run(
            [gz, "service", "-i", "-s", "/world/kic/set_pose"], env
        )
        observations["set_physics_info"] = _run(
            [gz, "service", "-i", "-s", "/world/kic/set_physics"], env
        )
        observations["joint_info"] = _run(
            [gz, "model", "-m", "piper_x", "-j", "joint1"], env
        )
        observations["version"] = _run([gz, "sim", "--versions"], env)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        log.close()
    services_text = str(observations.get("services", {}).get("stdout", ""))
    topics_text = str(observations.get("topics", {}).get("stdout", ""))
    joint_service_tokens = [
        token for token in services_text.splitlines() if "joint" in token.lower() and "set" in token.lower()
    ]
    joint_topic_tokens = [
        token for token in topics_text.splitlines() if "joint" in token.lower()
    ]
    payload = {
        "schema": "jcheng.kic.gazebo_runtime_blocker.v1",
        "task": "KIC-20261208-G1.1",
        "test_kind": "GAZEBO_RUNTIME_INTERFACE_PROBE",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "gazebo_partition": partition,
        "world": str(world),
        "sdf": str(sdf),
        "observations": observations,
        "joint_setter_services": joint_service_tokens,
        "joint_topics": joint_topic_tokens,
        "blocker": {
            "status": "BLOCKED" if not joint_service_tokens and not joint_topic_tokens else "CHECK",
            "code": "NO_ARBITRARY_JOINT_STATE_SETTER",
            "reason": (
                "The server advertises /world/<world>/set_pose for entity poses and "
                "/world/<world>/set_physics for physics parameters, but no joint-state "
                "setter service or joint command topic for a static kinematic test."
            ),
            "mimic_log": [
                line
                for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines()
                if "mimic" in line.lower()
            ],
        },
        "not_a_verification": [
            "SDFormat conversion is not a Gazebo runtime test.",
            "set_pose on a link is not a joint-state setter.",
            "A mock or static converter result cannot make this gate PASS.",
        ],
        "reproduction": [
            "source /opt/ros/jazzy/setup.bash",
            "PYTHONPATH=ros2_ws/src/jcheng_simulation_robots python3 scripts/kic_gazebo_runtime_blocker.py --sdf /tmp/kic_gazebo/piper_x.sdf --out ...",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(json.dumps({"blocker": payload["blocker"]["status"], "joint_setter_services": joint_service_tokens, "joint_topics": joint_topic_tokens}, indent=2))
    return 0 if payload["blocker"]["status"] == "BLOCKED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
