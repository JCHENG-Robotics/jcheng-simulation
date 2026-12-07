#!/usr/bin/env python3
"""DTC demo chain: grasp the tray, move it over the slot, lower and release.

OFFLINE SIMULATION DEMO ONLY. The arm trajectory is synthesised with the
repo's piper_x IK; it is not a recorded real trajectory and it does not prove
grasp force or seating depth. Screenshots are captured from the Gazebo window.

Usage:
    python3 scripts/dtc_demo_chain.py --out evidence/20261207_dtc/demo_chain.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SYSTEM = Path("/home/jerichocheng/01_Projects/jcheng-robotics/jcheng-system")
sys.path.insert(0, str(SYSTEM / "ros2_ws/src/jcheng_system_core"))
sys.path.insert(0, str(ROOT / "scripts"))

from jcheng_system_core.kinematics import ArmChain, inverse, tool_from_offset  # noqa: E402

import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.node import Node  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint  # noqa: E402
from builtin_interfaces.msg import Duration  # noqa: E402

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
LIMITS = {
    "joint1": (-2.6179938, 2.6179938),
    "joint2": (0.0, 3.1415926),
    "joint3": (-2.9670597, 0.0),
    "joint4": (-1.553343, 1.553343),
    "joint5": (-1.553343, 1.553343),
    "joint6": (-2.88, 2.88),
}
SLOT_X = 0.18568
TRAY_START_X = 0.30
# tool pointing straight down, fingers closing along y
DOWN = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])


def _target(x, y, z):
    t = np.eye(4)
    t[:3, :3] = DOWN
    t[:3, 3] = [x, y, z]
    return t


def _solve(chain, tool, seed, x, y, z):
    result = inverse(chain, _target(x, y, z), seed, LIMITS, tool=tool, margin_rad=0.01)
    return list(result.positions), result.position_error_m


class Demo(Node):
    def __init__(self):
        super().__init__("dtc_demo_chain")
        self.arm = ActionClient(
            self, FollowJointTrajectory, "/sim/arm_controller/follow_joint_trajectory"
        )
        self.grip = ActionClient(
            self, FollowJointTrajectory, "/sim/gripper_controller/follow_joint_trajectory"
        )

    def send(self, client, positions, seconds, names):
        if not client.wait_for_server(timeout_sec=15.0):
            return False
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(names)
        count = 6 if len(positions) == 6 else 1
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        traj.points.append(point)
        goal.trajectory = traj
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        handle = future.result()
        if handle is None or not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=seconds + 15.0)
        return result.result() is not None and result.result().status == 4


def _gazebo_window():
    out = subprocess.run(
        ["xwininfo", "-root", "-tree", "-display", ":1"],
        capture_output=True, text=True, timeout=10,
    ).stdout
    for line in out.splitlines():
        if '"Gazebo Sim"' in line and "gz-sim-gui" in line:
            return line.split()[0]
    return None


def _capture(path: Path) -> bool:
    window = _gazebo_window()
    if not window:
        return False
    xwd = path.with_suffix(".xwd")
    subprocess.run(
        ["xwd", "-id", window, "-display", ":1", "-out", str(xwd)],
        capture_output=True, timeout=20,
    )
    if not xwd.is_file():
        return False
    raw = xwd.read_bytes()
    h = struct.unpack(">25I", raw[:100])
    hs, w, hh, bo, bpl, rm, gm, bm, nc = (
        h[0], h[4], h[5], h[7], h[12], h[14], h[15], h[16], h[19]
    )
    pix = np.frombuffer(raw[hs + nc * 12:hs + nc * 12 + bpl * hh], dtype=np.uint8)
    pix = pix.reshape(hh, bpl)[:, : w * 4].reshape(hh, w, 4)
    if bo == 0:
        vals = (pix[:, :, 0].astype(np.uint32) | (pix[:, :, 1].astype(np.uint32) << 8)
                | (pix[:, :, 2].astype(np.uint32) << 16) | (pix[:, :, 3].astype(np.uint32) << 24))
    else:
        vals = ((pix[:, :, 0].astype(np.uint32) << 24) | (pix[:, :, 1].astype(np.uint32) << 16)
                | (pix[:, :, 2].astype(np.uint32) << 8) | pix[:, :, 3].astype(np.uint32))
    sh = lambda m: (m & -m).bit_length() - 1
    img = np.dstack([
        ((vals & rm) >> sh(rm)).astype(np.uint8),
        ((vals & gm) >> sh(gm)).astype(np.uint8),
        ((vals & bm) >> sh(bm)).astype(np.uint8),
    ])
    Image.fromarray(img).save(path)
    xwd.unlink(missing_ok=True)
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)

    chain = ArmChain.from_file(SYSTEM / "configs/robots/piper_x/kinematics.yaml")
    tool = tool_from_offset(0.15)

    seed = [0.0, 1.2, -1.2, 0.0, 0.6, 0.0]
    poses = [
        ("pre_grasp", (TRAY_START_X, 0.0, 0.14)),
        ("grasp", (TRAY_START_X, 0.0, 0.02)),
    ]
    solutions = {}
    for name, xyz in poses:
        values, error = _solve(chain, tool, seed, *xyz)
        solutions[name] = values
        seed = values
    # lift and move while holding
    for name, xyz in [
        ("lift", (TRAY_START_X, 0.0, 0.14)),
        ("above_slot", (SLOT_X, 0.0, 0.14)),
        ("lower", (SLOT_X, 0.0, 0.075)),
        ("retreat", (SLOT_X, 0.0, 0.14)),
    ]:
        values, error = _solve(chain, tool, seed, *xyz)
        solutions[name] = values
        seed = values

    rclpy.init()
    node = Demo()
    evidence = {
        "task": "DTC-20261206-G1",
        "workstream": "C-demo-chain",
        "offline_only": True,
        "hardware_access": False,
        "trajectory_source": "synthetic IK waypoints, not a recorded real trajectory",
        "waypoints_rad": solutions,
        "steps": [],
    }
    shots = ROOT / "docs/figures"
    shots.mkdir(parents=True, exist_ok=True)
    try:
        _capture(shots / "demo_00_start.png")
        evidence["steps"].append({"step": "start", "ok": True})

        ok = node.send(node.arm, solutions["pre_grasp"], 3.0, JOINTS)
        evidence["steps"].append({"step": "pre_grasp", "ok": ok})
        _capture(shots / "demo_01_pre_grasp.png")

        ok = node.send(node.arm, solutions["grasp"], 3.0, JOINTS)
        evidence["steps"].append({"step": "grasp_pose", "ok": ok})
        _capture(shots / "demo_02_grasp.png")

        ok = node.send(node.grip, [0.0], 1.5, ["gripper"])
        evidence["steps"].append({"step": "gripper_close", "ok": ok})
        _capture(shots / "demo_03_closed.png")

        ok = node.send(node.arm, solutions["lift"], 2.0, JOINTS)
        evidence["steps"].append({"step": "lift", "ok": ok})

        ok = node.send(node.arm, solutions["above_slot"], 3.0, JOINTS)
        evidence["steps"].append({"step": "above_slot", "ok": ok})
        _capture(shots / "demo_04_above_slot.png")

        ok = node.send(node.arm, solutions["lower"], 2.5, JOINTS)
        evidence["steps"].append({"step": "lower", "ok": ok})
        _capture(shots / "demo_05_lowered.png")

        ok = node.send(node.grip, [0.095], 1.5, ["gripper"])
        evidence["steps"].append({"step": "gripper_open", "ok": ok})
        _capture(shots / "demo_06_released.png")

        ok = node.send(node.arm, solutions["retreat"], 2.0, JOINTS)
        evidence["steps"].append({"step": "retreat", "ok": ok})
        time.sleep(1.0)
        _capture(shots / "demo_07_final.png")
    finally:
        node.destroy_node()
        rclpy.shutdown()

    out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
