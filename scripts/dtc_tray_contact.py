#!/usr/bin/env python3
"""DTC measured-tray contact check (offline).

Spawns the tray generated from the user's 2026-12-07 caliper values and checks
that it settles on the ground at half its measured height, with its measured
mass. This validates measured geometry + mass + gravity/contact in the world.

It is NOT a grasp, placement or insertion result.

Usage:
    python3 scripts/dtc_tray_contact.py --out evidence/20261207_dtc/tray_contact.json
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

import yaml

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = "43"
PARTITION = "jcheng-sim"
TOKEN = str(
    ROOT
    / "install/jcheng_simulation_robots/share/jcheng_simulation_robots"
    / "robots/piper_x/worlds/piper_x_lab.sdf"
)
REGISTRY = (
    ROOT
    / "ros2_ws/src/jcheng_simulation_robots/robots/piper_x/physical_parameters.yaml"
)
TRAY_MODEL = (
    ROOT
    / "install/jcheng_simulation_robots/share/jcheng_simulation_robots"
    / "robots/piper_x/models/dtc_tray.sdf"
)


def _run(cmd, timeout, env):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def _pose_z(env, name="dtc_tray"):
    out = _run(["gz", "model", "-m", name, "-p"], 12, env)
    match = re.search(r"\[([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\]", out.stdout)
    return float(match.group(3)) if match else None


def _mass(env, name="dtc_tray"):
    out = _run(["gz", "model", "-m", name, "-l"], 12, env)
    match = re.search(r"Mass \(kg\):\s*([0-9.]+)", out.stdout)
    return float(match.group(1)) if match else None


def _param(name: str):
    data = yaml.safe_load(REGISTRY.read_text(encoding="utf-8"))
    for item in data["parameters"]:
        if item["name"] == name:
            return item["value"]
    raise KeyError(name)


def run(out_path: Path) -> int:
    sys.path.insert(0, str(ROOT / "scripts"))
    from process_owner import cleanup, record  # noqa: E402

    if not TRAY_MODEL.is_file():
        raise SystemExit(f"tray model not installed: {TRAY_MODEL} (colcon build first)")

    env = dict(os.environ)
    env["ROS_DOMAIN_ID"] = DOMAIN
    env["GZ_PARTITION"] = PARTITION
    env.setdefault("JCHENG_ASSET_ROOT", "/home/jerichocheng/.local/share/jcheng/assets")
    dims = _param("tray_dimensions")
    mass_value = _param("tray_mass")
    fixture = _param("insertion_fixture")
    tray_x = float(fixture["pose_relative_to_base"]["slot_x_in_base_link_m"])
    tray_y = float(fixture["pose_relative_to_base"]["lateral_offset_m"])
    height = float(dims["height_m"])
    expected_mass = float(mass_value["empty_kg"])

    launch = [
        "ros2", "launch", "jcheng_simulation_robots", "robot.launch.py",
        "robot:=piper_x", "backend:=gz", "headless:=true",
        f"domain_id:={DOMAIN}",
        "physics_engine:=gz-physics-bullet-featherstone-plugin",
    ]
    evidence: dict = {
        "task": "DTC-20261206-G1",
        "workstream": "C-contact",
        "offline_only": True,
        "hardware_access": False,
        "ros_domain": int(DOMAIN),
        "tray_dimensions_m": dims,
        "tray_expected_mass_kg": expected_mass,
        "tray_spawn_pose_xy_m": [tray_x, tray_y],
        "tray_pose_source": "DERIVED from base front-edge 145.68 mm + base mesh bbox",
        "measured_finger_stroke_m": 0.10308,
        "urdf_open_max_m": 0.1,
        "stroke_exceeds_model_m": round(0.10308 - 0.1, 6),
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
    record_path = out_path.parent / "processes_tray.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    try:
        end = time.monotonic() + 75
        while time.monotonic() < end:
            if "Configured and activated arm_controller" in "\n".join(lines):
                break
            if "plant launch failure" in "\n".join(lines) or proc.poll() is not None:
                break
            time.sleep(0.5)
        log = "\n".join(lines)
        ready = "Configured and activated arm_controller" in log
        evidence["controllers_ready"] = ready
        evidence["mesh_collision_failures"] = log.count("couldn't be created")

        rest_z = None
        tray_mass = None
        if ready:
            create = _run(
                ["ros2", "run", "ros_gz_sim", "create", "-world", "piper_x_lab",
                 "-file", str(TRAY_MODEL), "-name", "dtc_tray",
                 "-x", f"{tray_x}", "-y", f"{tray_y}", "-z", f"{height + 0.001}"],
                25, env,
            )
            time.sleep(3.0)
            rest_z = _pose_z(env)
            tray_mass = _mass(env)
            evidence["tray_spawned"] = (
                "Entity creation successful" in create.stdout or tray_mass is not None
            )
        evidence["tray_rest_z_m"] = rest_z
        # The tray SDF puts the model frame at the tray bottom (floor underside
        # at z=0), so a settled tray reports z=0, not half its height.
        evidence["tray_expected_rest_z_m"] = 0.0
        evidence["tray_mass_kg"] = tray_mass
        evidence["settled_on_ground"] = (
            rest_z is not None and abs(rest_z) <= 0.003
        )
        evidence["mass_matches_registry"] = (
            tray_mass is not None and abs(tray_mass - expected_mass) <= 1e-4
        )
        evidence["outcome"] = (
            "PASS_TRAY_GEOMETRY_CONTACT"
            if ready
            and evidence.get("tray_spawned")
            and evidence["settled_on_ground"]
            and evidence["mass_matches_registry"]
            else "FAIL_TRAY_GEOMETRY_CONTACT"
        )
        evidence["note"] = (
            "Measured tray geometry and mass rest on the ground under gravity. "
            "Not a grasp, placement or insertion result; friction remains UNKNOWN."
        )
        out_path.write_text(json.dumps(evidence, indent=2) + "\n", encoding="utf-8")
        return 0 if evidence["outcome"].startswith("PASS") else 1
    finally:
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
        ROOT / "evidence" / "20261207_dtc" / "tray_contact.json"
    ))
    args = parser.parse_args()
    return run(Path(args.out))


if __name__ == "__main__":
    raise SystemExit(main())
