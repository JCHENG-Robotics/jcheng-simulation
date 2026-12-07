#!/usr/bin/env python3
"""DTC slot seating test: vertical drop of the measured tray into the pocket.

Spawns the static slot plate (opening 129 x 87, depth 4.89, plate 9.12) and the
measured tray (128 x 86 x 44, 69 g), then drops the tray from above.

Centered: the tray should seat with its bottom at the pocket floor, i.e. model
z ~= 0.00423 m (the tray model origin is its bottom).
Offset: with 0.5 mm per-side clearance, a 2 mm lateral offset must not seat
(it should rest on the rim at z >= ~0.009 m).

Offline only; domain 43; no device.

Usage:
    python3 scripts/dtc_slot_drop.py --offset-y 0.0 --out evidence/.../slot_drop_center.json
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

ROOT = Path(__file__).resolve().parents[1]
DOMAIN = "43"
PARTITION = "jcheng-sim"
TOKEN = str(
    ROOT
    / "install/jcheng_simulation_robots/share/jcheng_simulation_robots"
    / "robots/piper_x/worlds/piper_x_lab.sdf"
)
SHARE = ROOT / "install/jcheng_simulation_robots/share/jcheng_simulation_robots/robots/piper_x/models"
TRAY = SHARE / "dtc_tray.sdf"
PLATE = SHARE / "dtc_slot_plate.sdf"
SLOT_X = 0.18568


def _run(cmd, timeout, env):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=env)


def _pose_z(env, name):
    out = _run(["gz", "model", "-m", name, "-p"], 12, env)
    match = re.search(r"\[([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\]", out.stdout)
    return float(match.group(3)) if match else None


def run(out_path: Path, offset_y: float) -> int:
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
    evidence = {
        "task": "DTC-20261206-G1",
        "workstream": "C5-slot-seating",
        "offline_only": True,
        "hardware_access": False,
        "ros_domain": int(DOMAIN),
        "tray": "128x86x44 mm, 69 g",
        "slot": "129x87 mm inner, 4.89 mm deep, plate 9.12 mm",
        "offset_y_m": offset_y,
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    proc = subprocess.Popen(
        launch, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env=env, start_new_session=True,
    )
    lines: list[str] = []

    def reader(stream):
        try:
            for line in stream:
                lines.append(line.rstrip())
        except Exception:
            return

    threading.Thread(target=reader, args=(proc.stdout,), daemon=True).start()
    record_path = out_path.parent / "processes_slot.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)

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
        tray_z = None
        if ready:
            plate = _run(
                ["ros2", "run", "ros_gz_sim", "create", "-world", "piper_x_lab",
                 "-file", str(PLATE), "-name", "dtc_slot_plate",
                 "-x", str(SLOT_X), "-y", "0", "-z", "0"],
                25, env,
            )
            evidence["plate_spawned"] = "Entity creation successful" in plate.stdout
            tray = _run(
                ["ros2", "run", "ros_gz_sim", "create", "-world", "piper_x_lab",
                 "-file", str(TRAY), "-name", "dtc_tray",
                 "-x", str(SLOT_X), "-y", str(offset_y), "-z", "0.06312"],
                25, env,
            )
            evidence["tray_spawned"] = "Entity creation successful" in tray.stdout
            time.sleep(2.5)
            tray_z = _pose_z(env, "dtc_tray")
            evidence["plate_present"] = _pose_z(env, "dtc_slot_plate") is not None
            evidence["tray_present"] = tray_z is not None
        evidence["tray_z_m"] = tray_z
        seated = tray_z is not None and abs(tray_z - 0.00423) <= 0.0008
        evidence["seated"] = bool(seated)
        if offset_y == 0.0:
            evidence["expected"] = "seated at the pocket floor (~0.00423 m)"
            evidence["outcome"] = "PASS_CENTERED_SEATED" if seated else "FAIL_CENTERED"
        else:
            evidence["expected"] = "blocked by the rim (z >= ~0.009 m)"
            evidence["outcome"] = "PASS_OFFSET_BLOCKED" if not seated else "FAIL_OFFSET_SEATED"
        evidence["note"] = (
            "Vertical drop only; no robot motion, no grasp. The plate outer "
            "envelope (160x125) is an ASSUMED size."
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
    parser.add_argument("--offset-y", type=float, default=0.0)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    return run(Path(args.out), args.offset_y)


if __name__ == "__main__":
    raise SystemExit(main())
