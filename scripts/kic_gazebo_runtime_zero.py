#!/usr/bin/env python3
"""KIC-20261208-G1: read the real Gazebo runtime state at the zero pose.

The current Gazebo build exposes no joint-state setter for an arbitrary static
configuration, so this script only verifies the zero configuration.  It starts
``gz sim`` in a unique partition with gravity disabled, reads one
``/world/<world>/pose/info`` message, and compares the published link poses
with the reference FK.  It kills only the PID it started.

Usage (ROS Jazzy sourced):
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_gazebo_runtime_zero.py \
      --sdf /tmp/kic_gazebo/piper_x.sdf \
      --out evidence/20261208_kic/gazebo_runtime_zero.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import (  # noqa: E402
    KicChain,
    orientation_error,
    translation_error,
)

TRANSLATION_TOL_M = 1e-4
ORIENTATION_TOL_RAD = 1e-4
LINKS = ("link1", "link2", "link3", "link4", "link5", "link6", "gripper_link1", "gripper_link2")


def _quaternion_matrix(values: dict[str, float]) -> np.ndarray:
    x = float(values.get("x", 0.0))
    y = float(values.get("y", 0.0))
    z = float(values.get("z", 0.0))
    w = float(values.get("w", 1.0))
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm == 0.0:
        raise ValueError("zero quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _pose(entry: dict[str, object]) -> np.ndarray:
    position = entry.get("position") or {}
    orientation = entry.get("orientation") or {"w": 1.0}
    pose = np.eye(4)
    pose[:3, 3] = [
        float(position.get("x", 0.0)),
        float(position.get("y", 0.0)),
        float(position.get("z", 0.0)),
    ]
    pose[:3, :3] = _quaternion_matrix(orientation)
    return pose


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdf", required=True)
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--out", required=True)
    parser.add_argument("--timeout-s", type=float, default=30.0)
    args = parser.parse_args()
    gz = shutil.which("gz")
    if gz is None:
        print("gz not on PATH; source /opt/ros/jazzy/setup.bash", file=sys.stderr)
        return 2
    asset_root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = asset_root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    arm = Path(args.arm_urdf) if args.arm_urdf else base / "piper_x_description.urdf"
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else base / "piper_x_with_gripper_description.xacro"
    sdf = Path(args.sdf).resolve()
    chain = KicChain.from_urdf(arm, gripper)
    partition = f"kic-g1-zero-{os.getpid()}"
    work = Path("/tmp/kic_gazebo_runtime_zero")
    work.mkdir(parents=True, exist_ok=True)
    world = work / "kic_zero_world.sdf"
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
    env = dict(os.environ)
    env["GZ_PARTITION"] = partition
    env["GZ_SIM_RESOURCE_PATH"] = str(asset_root / "piper_x" / "prefix" / "share") + os.pathsep + env.get("GZ_SIM_RESOURCE_PATH", "")
    log_path = work / "gazebo.log"
    log = log_path.open("w", encoding="utf-8")
    process = subprocess.Popen([gz, "sim", "-s", "-r", str(world)], stdout=log, stderr=subprocess.STDOUT, env=env)
    captured = work / "pose_info.json"
    error_path = work / "pose_info.err"
    try:
        deadline = time.monotonic() + args.timeout_s
        ready = False
        while time.monotonic() < deadline:
            if process.poll() is not None:
                break
            listed = subprocess.run([gz, "topic", "-l"], capture_output=True, text=True, env=env, timeout=5)
            if "/world/kic/pose/info" in listed.stdout:
                ready = True
                break
            time.sleep(0.5)
        if not ready:
            raise RuntimeError("Gazebo pose topic did not appear before the timeout")
        echo = subprocess.run(
            [gz, "topic", "-e", "-t", "/world/kic/pose/info", "-n", "1", "--json-output"],
            capture_output=True,
            text=True,
            env=env,
            timeout=15,
        )
        if echo.returncode != 0:
            error_path.write_text(echo.stderr, encoding="utf-8")
            raise RuntimeError("gz topic echo failed")
        captured.write_text(echo.stdout, encoding="utf-8")
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
        log.close()
    message = json.loads(captured.read_text(encoding="utf-8"))
    by_name = {entry["name"]: entry for entry in message.get("pose", [])}
    reference = chain.forward({})
    errors: dict[str, object] = {}
    failures: list[dict[str, object]] = []
    all_t: list[float] = []
    all_r: list[float] = []
    for link in LINKS:
        if link not in by_name:
            failures.append({"link": link, "reason": "missing from pose/info"})
            continue
        actual = _pose(by_name[link])
        et = translation_error(reference[link], actual)
        er = orientation_error(reference[link], actual)
        all_t.append(et)
        all_r.append(er)
        errors[link] = {"translation_error_m": et, "orientation_error_rad": er}
        if et > TRANSLATION_TOL_M or er > ORIENTATION_TOL_RAD:
            failures.append({"link": link, "translation_error_m": et, "orientation_error_rad": er})
    payload = {
        "schema": "jcheng.kic.engine_consistency.v1",
        "task": "KIC-20261208-G1",
        "test_kind": "GAZEBO_RUNTIME_ZERO_STATE",
        "description": (
            "Real gz sim process, gravity disabled, one pose/info message at the zero "
            "joint configuration. It is not an arbitrary-state or dynamics test."
        ),
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "gazebo": {
            "gz": gz,
            "partition": partition,
            "world": str(world),
            "sdf": str(sdf),
            "log": str(log_path),
            "log_tail": log_path.read_text(encoding="utf-8", errors="replace").splitlines()[-10:],
        },
        "thresholds": {
            "translation_m": TRANSLATION_TOL_M,
            "orientation_rad": ORIENTATION_TOL_RAD,
            "protocol": "jcheng-simulation/docs/KIC-ACCEPTANCE-PROTOCOL.md",
        },
        "configuration": "zero",
        "links": errors,
        "failure_count": len(failures),
        "failures": failures,
        "verdict": "PASS" if errors and not failures else ("FAIL" if failures else "BLOCKED"),
        "limitations": [
            "Only the zero configuration is verified; arbitrary static joint states need a Gazebo joint setter or a dedicated plugin.",
            "The Gazebo build logs that Bullet Featherstone does not create mimic constraints; finger joints do not follow the master joint in physics.",
            "This is a model-conversion/runtime-pose check, not physical calibration or dynamics.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(f"verdict={payload['verdict']} failures={len(failures)}")
    return 0 if payload["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
