#!/usr/bin/env python3
"""DTC-CRM C2/C3 in Gazebo: attempted, contact channel unavailable in this build.

STATUS: the motion sequence runs, but this build publishes nothing on
`/world/<world>/contacts` (no publisher, verified in a minimal dartsim world
too), so no contact event reaches ROS. Contact-level C2/C3 evidence is therefore
recorded in MuJoCo instead: `scripts/dtc_crm_mujoco_c2c3.py`. This script is kept
as the Gazebo-side reproduction of that defect, not as contact evidence.

Launches the plant with the contact-enabled diagnostic world, spawns the measured
plate and tray, brings the gripper onto the tray, closes, lifts, holds and
releases, and records real Gazebo contact events plus tray poses.

Offline only: domain 43, no device.

Usage:
    python3 scripts/dtc_crm_c2c3.py --out evidence/20261208_crm/c2c3.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SYSTEM = Path("/home/jerichocheng/01_Projects/jcheng-robotics/jcheng-system")
sys.path.insert(0, str(SYSTEM / "ros2_ws/src/jcheng_system_core"))
sys.path.insert(0, str(ROOT / "scripts"))

from jcheng_system_core.kinematics import ArmChain, inverse, tool_from_offset  # noqa: E402

import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.node import Node  # noqa: E402
from control_msgs.action import FollowJointTrajectory  # noqa: E402
from ros_gz_interfaces.msg import Contacts  # noqa: E402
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
TRAY_X = 0.34
# joint6 = 0 branch: fingers close across y so the 86 mm walls are pinched. The
# other IK branch (joint6 = -1.5708) closes across x, where the tray is 122 mm
# wide outer-to-outer and cannot be pinched by a 100 mm opening - that branch
# produced the first, invalid no-grasp Gazebo run.
DOWN = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
DOMAIN = "43"
PARTITION = "jcheng-sim"


def _target(x, y, z):
    t = np.eye(4)
    t[:3, :3] = DOWN
    t[:3, 3] = [x, y, z]
    return t


def _run(cmd, timeout, env):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def _pose(env, name):
    out = _run(["gz", "model", "-m", name, "-p"], 12, env)
    match = re.search(r"\[([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\]", out.stdout)
    return [float(match.group(i)) for i in (1, 2, 3)] if match else None


class C2C3(Node):
    def __init__(self):
        super().__init__("dtc_crm_c2c3")
        self.contacts: list[dict] = []
        self.create_subscription(Contacts, "/world/piper_x_lab/contacts", self._on_contacts, 50)
        self.arm = ActionClient(self, FollowJointTrajectory, "/sim/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self, FollowJointTrajectory, "/sim/gripper_controller/follow_joint_trajectory")

    def _on_contacts(self, msg: Contacts) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for contact in msg.contacts:
            self.contacts.append(
                {
                    "t": round(stamp, 4),
                    "c1": contact.collision1.name,
                    "c2": contact.collision2.name,
                }
            )

    def send(self, client, positions, seconds, names):
        if not client.wait_for_server(timeout_sec=30.0):
            return False
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(names)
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


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    # The rclpy node itself must join the simulation domain; the env dict only
    # reaches the subprocesses.
    os.environ["ROS_DOMAIN_ID"] = DOMAIN
    os.environ["GZ_PARTITION"] = PARTITION

    chain = ArmChain.from_file(SYSTEM / "configs/robots/piper_x/kinematics.yaml")
    tool = tool_from_offset(0.15)
    seed = [0.0, 1.2, -1.2, 0.0, 0.6, 0.0]
    poses = {}
    for name, xyz in [
        ("pre_grasp", (TRAY_X, 0.0, 0.14)),
        ("grasp", (TRAY_X, 0.0, 0.02)),
        ("lift", (TRAY_X, 0.0, 0.14)),
        ("release", (TRAY_X, 0.0, 0.14)),
        ("retreat", (TRAY_X, 0.0, 0.14)),
    ]:
        result = inverse(chain, _target(*xyz), seed, LIMITS, tool=tool, margin_rad=0.01)
        poses[name] = list(result.positions)
        seed = list(result.positions)

    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = DOMAIN
    env["GZ_PARTITION"] = PARTITION
    env.setdefault("JCHENG_ASSET_ROOT", "/home/jerichocheng/.local/share/jcheng/assets")
    world = str(ROOT / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/worlds/dtc_crm_lab.sdf")
    models = ROOT / "install/jcheng_simulation_robots/share/jcheng_simulation_robots/robots/piper_x/models"
    if not Path(world).is_file():
        world = str(models.parent.parent / "worlds/dtc_crm_lab.sdf")

    evidence = {
        "task": "DTC-CRM-20261208-G1",
        "workstream": "C2-C3",
        "offline_only": True,
        "hardware_access": False,
        "parameter_profile": "measured-plus-assumptions",
        "friction_assumption": 0.30,
        "trajectory_source": "synthetic IK waypoints",
    }
    launch = [
        "ros2", "launch", "jcheng_simulation_robots", "robot.launch.py",
        "robot:=piper_x", "backend:=gz", "headless:=true",
        f"domain_id:={DOMAIN}", f"world:={world}",
        "physics_engine:=gz-physics-bullet-featherstone-plugin",
    ]
    proc = subprocess.Popen(launch, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, env=env, start_new_session=True)
    lines: list[str] = []

    def reader(stream):
        try:
            for line in stream:
                lines.append(line.rstrip())
        except Exception:
            return

    threading.Thread(target=reader, args=(proc.stdout,), daemon=True).start()
    bridge = None
    try:
        end = time.monotonic() + 75
        while time.monotonic() < end:
            if "Configured and activated arm_controller" in "\n".join(lines):
                break
            if "plant launch failure" in "\n".join(lines) or proc.poll() is not None:
                break
            time.sleep(0.5)
        ready = "Configured and activated arm_controller" in "\n".join(lines)
        evidence["controllers_ready"] = ready
        if not ready:
            evidence["outcome"] = "BLOCKED_PLANT"
            out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
            return 1

        for name, path, pose in (
            ("dtc_slot_plate", models / "dtc_slot_plate.sdf", [SLOT_X, 0.0, 0.0]),
            ("dtc_tray", models / "dtc_tray.sdf", [TRAY_X, 0.0, 0.0]),
        ):
            _run(["ros2", "run", "ros_gz_sim", "create", "-world", "piper_x_lab",
                  "-file", str(path), "-name", name, "-x", str(pose[0]),
                  "-y", str(pose[1]), "-z", str(pose[2])], 25, env)
        time.sleep(1.0)
        evidence["tray_start"] = _pose(env, "dtc_tray")

        # start_new_session so the bridge can be killed with its own process
        # group: terminating the `ros2 run` wrapper alone leaves the
        # parameter_bridge child behind (three such orphans were found after
        # earlier runs).
        bridge = subprocess.Popen(
            ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
             "/world/piper_x_lab/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"],
            stdout=open("/tmp/crm_bridge.log","w"), stderr=subprocess.STDOUT, env=env,
            start_new_session=True,
        )
        time.sleep(3.0)

        rclpy.init()
        node = C2C3()
        steps = []
        try:
            # A fresh Gazebo launch starts with the fingers closed; open them
            # before the descent so the grasp procedure matches the MuJoCo
            # trial (closed fingers would push the tray instead of
            # surrounding its walls).
            steps.append(("gripper_open_initial", node.send(node.grip, [0.095], 1.5, ["gripper"])))
            steps.append(("pre_grasp", node.send(node.arm, poses["pre_grasp"], 3.0, JOINTS)))
            steps.append(("grasp_pose", node.send(node.arm, poses["grasp"], 3.0, JOINTS)))
            steps.append(("gripper_close", node.send(node.grip, [0.0], 1.5, ["gripper"])))
            after_close = _pose(env, "dtc_tray")
            steps.append(("lift", node.send(node.arm, poses["lift"], 2.5, JOINTS)))
            hold_start = _pose(env, "dtc_tray")
            time.sleep(2.0)
            hold_end = _pose(env, "dtc_tray")
            steps.append(("gripper_open", node.send(node.grip, [0.095], 1.5, ["gripper"])))
            steps.append(("retreat", node.send(node.arm, poses["retreat"], 2.0, JOINTS)))
            after_release = _pose(env, "dtc_tray")
        finally:
            node.destroy_node()
            rclpy.shutdown()

        evidence["steps"] = steps
        evidence["tray_after_close"] = after_close
        evidence["tray_hold_start"] = hold_start
        evidence["tray_hold_end"] = hold_end
        evidence["tray_after_release"] = after_release
        evidence["contact_events"] = node.contacts

        gripper_pairs = [
            c for c in node.contacts
            if ("gripper_link" in c["c1"] and ("wall_" in c["c2"] or "floor_collision" in c["c2"]))
            or ("gripper_link" in c["c2"] and ("wall_" in c["c1"] or "floor_collision" in c["c1"]))
        ]
        evidence["c2_contact_pairs"] = len(gripper_pairs)
        evidence["c2"] = "CONTACT_DETECTED" if gripper_pairs else "NO_CONTACT"
        if hold_start and hold_end:
            lift = round(hold_end[2] - (after_close[2] if after_close else 0.0), 4)
            slip = round(float(np.linalg.norm(np.array(hold_end) - np.array(hold_start))), 4)
            evidence["lift_m"] = lift
            evidence["hold_slip_m"] = slip
            evidence["c3"] = "LIFTED" if lift > 0.03 else "GRASP_FAILED"
            evidence["c3_hold"] = "STABLE" if slip < 0.01 else "SLIP"
        else:
            evidence["c3"] = "UNKNOWN"
            evidence["c3_hold"] = "UNKNOWN"
        evidence["outcome"] = f"C2_{evidence['c2']}_C3_{evidence['c3']}"
        out.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")

        try:
            record = ROOT / "scripts/process_owner.py"
            sys.path.insert(0, str(ROOT / "scripts"))
            from process_owner import cleanup, record as record_owner  # noqa: E402
            record_owner(str(models), ROOT / "evidence/20261208_crm/processes.json")
            cleanup(ROOT / "evidence/20261208_crm/processes.json")
        except Exception:
            pass
        return 0
    finally:
        if bridge is not None:
            try:
                os.killpg(os.getpgid(bridge.pid), signal.SIGINT)
            except OSError:
                bridge.terminate()
            try:
                bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(bridge.pid), signal.SIGKILL)
                except OSError:
                    pass
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except OSError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
