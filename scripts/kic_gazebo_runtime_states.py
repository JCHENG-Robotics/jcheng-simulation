#!/usr/bin/env python3
"""Compare Gazebo physics state after each joint reset with the PiPER X FK."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import urlsplit

from kic_gazebo_runtime_zero import LINKS, ORIENTATION_TOL_RAD, TRANSLATION_TOL_M, _pose

from jcheng_simulation_robots.kic_kinematics import (
    KicChain,
    deterministic_configurations,
    orientation_error,
    translation_error,
)

ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))
JOINTS = (*ARM_JOINTS, "gripper", "gripper_joint1", "gripper_joint2")
MEASURED_LINKS = ("base_link", *LINKS)
JOINT_TOL_RAD = 1e-5
JOINT_TOL_M = 1e-5
STEP_S = 1e-5
PHYSICS = "gz-physics-bullet-featherstone-plugin"


def _write_world(sdf: bytes, sdf_directory: Path, resource_root: Path, target: Path) -> None:
    parsed = ET.fromstring(sdf)
    if parsed.tag != "sdf" or len(parsed) != 1 or parsed[0].tag != "model":
        raise ValueError("expected an SDF document with a single model")
    model = parsed[0]
    if model.get("name") != "piper_x" or model.findall(".//plugin") or model.findall(".//include"):
        raise ValueError("expected a standalone PiPER X model without nested includes or plugins")
    for element in model.findall(".//uri"):
        uri = urlsplit((element.text or "").strip())
        if uri.scheme in {"model", "package"} and uri.netloc:
            relative = Path(uri.netloc) / uri.path.lstrip("/")
            if ".." in relative.parts:
                raise ValueError("SDF package resource must stay within its registered package path")
            local = (resource_root / relative).resolve()
        elif uri.scheme in {"", "file"} and not uri.netloc:
            local = (sdf_directory / uri.path).resolve()
        else:
            raise ValueError("SDF resources must be local files or locally installed models")
        if not local.is_file():
            raise ValueError(f"missing local SDF resource: {element.text}")
        element.text = local.as_uri()

    world = ET.fromstring(
        f"""<sdf version="1.11">
        <world name="kic_runtime">
          <gravity>0 0 0</gravity>
          <physics name="kic_step" type="ignored">
            <max_step_size>{STEP_S}</max_step_size>
            <real_time_factor>0</real_time_factor>
          </physics>
          <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
            <engine><filename>{PHYSICS}</filename></engine>
          </plugin>
        </world>
        </sdf>"""
    )
    world[0].append(model)
    ET.ElementTree(world).write(target, encoding="utf-8")


def _read_probe(path: Path, case_count: int) -> list[dict]:
    """Require a complete physics readout for each requested state."""
    samples: list[dict] = [{"joint": {}, "link": {}} for _ in range(case_count)]
    names = {"joint": set(JOINTS), "link": set(MEASURED_LINKS)}
    for row, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        try:
            index_text, kind, name, *values = line.split()
            index = int(index_text)
            if index < 0 or index >= case_count or kind not in names or name not in names[kind]:
                raise ValueError("unexpected case, entity kind or name")
            sample = samples[index][kind]
            if name in sample:
                raise ValueError("duplicate entity readout")
            coordinates = [float(value) for value in values]
            if not all(math.isfinite(value) for value in coordinates):
                raise ValueError("nonfinite coordinate")
            if kind == "joint" and len(coordinates) == 1:
                sample[name] = coordinates[0]
            elif kind == "link" and len(coordinates) == 7:
                if not math.isclose(math.hypot(*coordinates[3:]), 1.0, rel_tol=0, abs_tol=1e-6):
                    raise ValueError("non-unit link orientation")
                sample[name] = _pose({
                    "position": dict(zip("xyz", coordinates[:3])),
                    "orientation": dict(zip("xyzw", coordinates[3:])),
                })
            else:
                raise ValueError("wrong coordinate count")
        except ValueError as exc:
            raise ValueError(f"invalid physics readout at row {row}: {exc}") from exc
    for index, sample in enumerate(samples):
        for kind, expected in names.items():
            missing = expected - sample[kind].keys()
            if missing:
                raise ValueError(f"case {index} is missing {kind} readouts: {', '.join(sorted(missing))}")
    return samples


def _compare(cases: dict, samples: list[dict], chain: KicChain) -> dict:
    results, failures = {}, []
    for (name, values), sample in zip(cases.items(), samples, strict=True):
        expected = chain.resolve_configuration(values)
        measured = sample["joint"]
        errors = {joint: abs(expected[joint] - measured[joint]) for joint in JOINTS}
        arm_error = max(errors[joint] for joint in ARM_JOINTS)
        gripper_error = max(errors[joint] for joint in JOINTS if joint not in ARM_JOINTS)
        if arm_error > JOINT_TOL_RAD or gripper_error > JOINT_TOL_M:
            failures.append({"case": name, "reason": "joint readback outside tolerance"})
        reference = chain.forward(values)
        translation, orientation = {}, {}
        for link in MEASURED_LINKS:
            actual = sample["link"][link]
            translation[link] = translation_error(reference[link], actual)
            orientation[link] = orientation_error(reference[link], actual)
            if not math.isfinite(translation[link]) or not math.isfinite(orientation[link]):
                raise ValueError(f"nonfinite FK comparison for {name}/{link}")
            if translation[link] > TRANSLATION_TOL_M or orientation[link] > ORIENTATION_TOL_RAD:
                failures.append({"case": name, "link": link, "reason": "FK error outside tolerance"})
        results[name] = {
            "commanded": expected, "readback": measured,
            "max_arm_joint_error_rad": arm_error, "max_gripper_joint_error_m": gripper_error,
            "translation_error_m": translation, "orientation_error_rad": orientation,
        }
    return {
        "cases": results, "failures": failures,
        "joint_error": {
            "max_arm_rad": max(case["max_arm_joint_error_rad"] for case in results.values()),
            "max_gripper_m": max(case["max_gripper_joint_error_m"] for case in results.values()),
        },
        "translation_error": {"max_m": max(max(case["translation_error_m"].values()) for case in results.values())},
        "orientation_error": {"max_rad": max(max(case["orientation_error_rad"].values()) for case in results.values())},
        "verdict": "FAIL" if failures else "PASS",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", required=True, type=Path)
    parser.add_argument("--sdf", required=True, type=Path)
    parser.add_argument("--arm-urdf", type=Path)
    parser.add_argument("--gripper-xacro", type=Path)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    assets = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    vendor = assets / "piper_x/agx_arm_urdf-680fa925/piper_x/urdf"
    arm = args.arm_urdf or vendor / "piper_x_description.urdf"
    gripper = args.gripper_xacro or vendor / "piper_x_with_gripper_description.xacro"
    report = {
        "schema": "jcheng.kic.engine_consistency.v1",
        "test_kind": "GAZEBO_RUNTIME_JOINT_STATE_RESET",
        "offline_only": True, "hardware_access": False, "motion_authority": "none",
        "physical_calibration": "NO", "native_mimic": "NOT_EVALUATED",
        "physics": PHYSICS, "step_s": STEP_S,
        "thresholds": {
            "arm_joint_rad": JOINT_TOL_RAD, "gripper_joint_m": JOINT_TOL_M,
            "translation_m": TRANSLATION_TOL_M, "orientation_rad": ORIENTATION_TOL_RAD,
        },
    }
    try:
        sdf = args.sdf.read_bytes()
        chain = KicChain.from_urdf(arm, gripper)
        report["model"] = {"reference_fingerprint": chain.fingerprint, "sdf_sha256": hashlib.sha256(sdf).hexdigest()}
        cases = deterministic_configurations(chain)
        if not any(any(abs(values.get(joint, 0)) > 0 for joint in ARM_JOINTS) for values in cases.values()):
            raise ValueError("fixture has no nonzero arm case")
        probe = args.probe.resolve()
        report["gazebo_sim_sdk"] = subprocess.check_output(
            [str(probe), "--version"], text=True, timeout=10
        ).strip()
        with tempfile.TemporaryDirectory(prefix="kic-runtime-") as directory:
            work = Path(directory)
            world, inputs, output = work / "world.sdf", work / "states.txt", work / "measurements.txt"
            resource_root = assets / "piper_x/prefix/share"
            _write_world(sdf, args.sdf.parent, resource_root, world)
            with inputs.open("w", encoding="utf-8") as handle:
                for values in cases.values():
                    resolved = chain.resolve_configuration(values)
                    handle.write(" ".join(format(resolved[joint], ".17g") for joint in JOINTS) + "\n")
            env = dict(os.environ)
            env.update(
                GZ_PARTITION=f"kic-{uuid.uuid4().hex}", GZ_IP="127.0.0.1",
                GZ_SIM_RESOURCE_PATH=str(resource_root),
            )
            result = subprocess.run(
                [str(probe), str(world), str(inputs), str(output)],
                env=env, text=True, capture_output=True, timeout=40,
            )
            if result.returncode != 0:
                print(result.stderr, file=sys.stderr)
                raise ValueError(f"physics probe failed with status {result.returncode}")
            report.update(_compare(cases, _read_probe(output, len(cases)), chain))
    except (ET.ParseError, OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
        report.update(verdict="BLOCKED", reason=str(exc))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{report['verdict']} {args.out}")
    return {"PASS": 0, "FAIL": 1, "BLOCKED": 2}[report["verdict"]]


if __name__ == "__main__":
    raise SystemExit(main())
