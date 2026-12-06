#!/usr/bin/env python3
"""DTC collision-closure evidence: engine, mesh loading and a contact probe.

OFFLINE ONLY. Runs the existing plant on ROS domain 43 with the Bullet
Featherstone engine, confirms that every Piper X collision mesh is built, and
drops a 0.05 m probe cube to show gravity + contact (it must rest at z≈0.025 m).

Processes are managed only through the worktree ownership token.

Usage:
    python3 scripts/dtc_collision_evidence.py --out evidence/.../dtc_collision.json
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
import uuid

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = "43"
PARTITION = "jcheng-sim"
TOKEN = str(
    ROOT
    / "install/jcheng_simulation_robots/share/jcheng_simulation_robots"
    / "robots/piper_x/worlds/piper_x_lab.sdf"
)
PROBE_SDF = (
    '<sdf version="1.9"><model name="dtc_probe">'
    "<static>false</static><link name=\"link\">"
    "<collision name=\"c\"><geometry><box><size>0.05 0.05 0.05</size></box></geometry></collision>"
    "<visual name=\"v\"><geometry><box><size>0.05 0.05 0.05</size></box></geometry></visual>"
    "<inertial><mass>0.05</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>"
    "</link></model></sdf>"
)


def _run(cmd: list[str], timeout: float, env: dict[str, str]):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def _pose_z(env: dict[str, str]) -> float | None:
    out = _run(["gz", "model", "-m", "dtc_probe", "-p"], 12, env)
    text = out.stdout
    match = re.search(r"\[([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\]", text)
    return float(match.group(3)) if match else None


def run(out_path: Path) -> int:
    sys.path.insert(0, str(ROOT / "scripts"))
    from process_owner import cleanup, record  # noqa: E402

    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = DOMAIN
    env["GZ_PARTITION"] = PARTITION
    env.setdefault("JCHENG_ASSET_ROOT", "/home/jerichocheng/.local/share/jcheng/assets")

    launch = [
        "ros2", "launch", "jcheng_simulation_robots", "robot.launch.py",
        "robot:=piper_x", "backend:=gz", "headless:=true",
        f"domain_id:={DOMAIN}",
        "physics_engine:=gz-physics-bullet-featherstone-plugin",
    ]
    evidence: dict = {
        "task": "DTC-20261206-G1",
        "workstream": "A-collision",
        "offline_only": True,
        "hardware_access": False,
        "ros_domain": int(DOMAIN),
        "engine_requested": "gz-physics-bullet-featherstone-plugin",
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    proc = subprocess.Popen(
        launch, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=env, start_new_session=True,
    )
    lines: list[str] = []

    def reader(stream) -> None:
        try:
            for line in stream:
                lines.append(line.rstrip())
        except Exception:
            return

    threading.Thread(target=reader, args=(proc.stdout,), daemon=True).start()
    record_path = out_path.parent / f"processes_{uuid.uuid4().hex[:6]}.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        end = time.monotonic() + 75
        while time.monotonic() < end:
            text = "\n".join(lines)
            if "Configured and activated arm_controller" in text:
                break
            if "plant launch failure" in text or proc.poll() is not None:
                break
            time.sleep(0.5)
        log = "\n".join(lines)
        ready = "Configured and activated arm_controller" in log
        evidence["controllers_ready"] = ready
        evidence["entity_created"] = "Entity creation successful" in log
        evidence["world_loaded"] = "Loading SDF world file" in log
        evidence["physics_engine"] = (
            "bullet-featherstone" if "bullet_featherstone::Plugin" in log else "unknown"
        )
        evidence["mesh_collision_failures"] = log.count("couldn't be created")
        evidence["mesh_collision_supported"] = (
            evidence["mesh_collision_failures"] == 0
            and "Mesh construction from an SDF has not been implemented" not in log
        )
        evidence["wall_deadline_failures"] = log.count("wall deadline exceeded")

        probe_z = None
        if ready:
            create = _run(
                ["ros2", "run", "ros_gz_sim", "create", "-world", "piper_x_lab",
                 "-name", "dtc_probe", "-string", PROBE_SDF,
                 "-x", "1.0", "-y", "0.0", "-z", "0.6"],
                25, env,
            )
            evidence["probe_spawned"] = "Entity creation successful" in create.stdout
            time.sleep(3.0)
            probe_z = _pose_z(env)
        evidence["probe_rest_z_m"] = probe_z
        evidence["gravity_contact_ok"] = (
            probe_z is not None and abs(probe_z - 0.025) <= 0.004
        )
        evidence["outcome"] = (
            "PASS_COLLISION_CLOSURE"
            if ready
            and evidence["mesh_collision_supported"]
            and evidence["entity_created"]
            and evidence["gravity_contact_ok"]
            and evidence["wall_deadline_failures"] == 0
            else "FAIL_COLLISION_CLOSURE"
        )
        evidence["note"] = (
            "Contact is shown by a free-fall probe resting on the ground plane. "
            "This is not a grasp, placement or insertion result."
        )
        out_path.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
        return 0 if evidence["outcome"].startswith("PASS") else 1
    finally:
        # Record ownership before terminating anything, then clean only it.
        try:
            record(TOKEN, record_path)
        except Exception:
            pass
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except OSError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            pass
        try:
            cleanup(record_path)
        except Exception:
            pass
        record_path.unlink(missing_ok=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=str(
        ROOT / "evidence" / "20261206_dtc" / "dtc_collision.json"
    ))
    args = parser.parse_args()
    return run(Path(args.out))


if __name__ == "__main__":
    raise SystemExit(main())
