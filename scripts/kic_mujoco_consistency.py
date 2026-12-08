#!/usr/bin/env python3
"""KIC-20261208-G1: static kinematic equivalence, URDF vs MuJoCo.

This is a ``KINEMATIC_STATE_TEST``.  It initialises ``qpos`` directly and calls
``mj_forward``; it is not actuator tracking, dynamics, contact or a physical
validation.

Usage (from the repository root):
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      /path/to/python-with-mujoco scripts/kic_mujoco_consistency.py \
      --out evidence/20261208_kic/mujoco_consistency.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import (  # noqa: E402
    KicChain,
    deterministic_configurations,
    orientation_error,
    translation_error,
)

TRANSLATION_TOL_M = 1e-4
ORIENTATION_TOL_RAD = 1e-4
LINKS = ("link1", "link2", "link3", "link4", "link5", "link6", "gripper_link1", "gripper_link2")


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _mujoco_limits(model) -> dict[str, tuple[float, float]]:
    import mujoco

    limits: dict[str, tuple[float, float]] = {}
    for index in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, index)
        if name is None:
            continue
        if model.jnt_limited[index]:
            lower, upper = model.jnt_range[index]
            limits[name] = (float(lower), float(upper))
    return limits


def _set_state(model, data, values: dict[str, float]) -> None:
    import mujoco

    for name, value in values.items():
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise ValueError(f"MuJoCo model has no joint {name!r}")
        data.qpos[model.jnt_qposadr[joint_id]] = value
    # The MJCF equality constraints are not solved by mj_forward; set the
    # mimic joints explicitly so the compared state is unambiguous.
    for name, parent, multiplier in (
        ("gripper_joint1", "gripper", 0.5),
        ("gripper_joint2", "gripper", -0.5),
    ):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id >= 0:
            data.qpos[model.jnt_qposadr[joint_id]] = multiplier * values.get(parent, 0.0)
    mujoco.mj_forward(model, data)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument(
        "--mujoco-xml",
        default=str(
            ROOT
            / "pipelines"
            / "piper_x_mujoco"
            / "rjx"
            / "mujoco"
            / "models"
            / "piper_x_gripper.xml"
        ),
    )
    parser.add_argument("--samples", type=int, default=300)
    parser.add_argument("--seed", type=int, default=20261208)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    try:
        import mujoco
    except ImportError:
        print("mujoco is not importable in this interpreter", file=sys.stderr)
        return 3
    arm_default, gripper_default = _assets()
    arm = Path(args.arm_urdf) if args.arm_urdf else arm_default
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else gripper_default
    xml = Path(args.mujoco_xml)
    if not arm.is_file() or not gripper.is_file() or not xml.is_file():
        print("missing model input", file=sys.stderr)
        return 2
    chain = KicChain.from_urdf(arm, gripper)
    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    mujoco_limits = _mujoco_limits(model)
    urdf_limits = chain.limits()

    # Fixed configurations from the reference protocol plus a deterministic
    # random sample inside the intersection of the two declared limit sets.
    configs = deterministic_configurations(chain)
    arm_names = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
    intersection: dict[str, tuple[float, float]] = {}
    for name in arm_names:
        u = urdf_limits[name]
        m = mujoco_limits.get(name)
        if u["lower"] is None or u["upper"] is None:
            raise ValueError(f"URDF lacks limits for {name}")
        if m is None:
            intersection[name] = (float(u["lower"]), float(u["upper"]))
        else:
            intersection[name] = (max(float(u["lower"]), m[0]), min(float(u["upper"]), m[1]))
    rng = np.random.default_rng(args.seed)
    for index in range(args.samples):
        values = {
            name: float(rng.uniform(lower, upper))
            for name, (lower, upper) in intersection.items()
        }
        values["gripper"] = float(rng.uniform(0.0, 0.1))
        configs[f"random_{index:04d}"] = values

    results: dict[str, object] = {}
    all_translation: list[float] = []
    all_orientation: list[float] = []
    failures: list[dict[str, object]] = []
    worst: tuple[float, str, str] | None = None
    for name, values in configs.items():
        _set_state(model, data, values)
        reference = chain.forward(values)
        item: dict[str, object] = {"q": {key: float(value) for key, value in sorted(values.items())}, "links": {}}
        for link in LINKS:
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link)
            if body_id < 0:
                failures.append({"configuration": name, "link": link, "reason": "body missing"})
                continue
            actual = np.eye(4)
            actual[:3, 3] = data.xpos[body_id]
            actual[:3, :3] = data.xmat[body_id].reshape(3, 3)
            et = translation_error(reference[link], actual)
            er = orientation_error(reference[link], actual)
            all_translation.append(et)
            all_orientation.append(er)
            item["links"][link] = {"translation_error_m": et, "orientation_error_rad": er}
            if worst is None or et > worst[0]:
                worst = (et, name, link)
            if et > TRANSLATION_TOL_M or er > ORIENTATION_TOL_RAD:
                failures.append(
                    {
                        "configuration": name,
                        "link": link,
                        "translation_error_m": et,
                        "orientation_error_rad": er,
                    }
                )
        observation = chain.gripper_observation(reference)
        item["gripper"] = observation
        results[name] = item
    payload = {
        "schema": "jcheng.kic.engine_consistency.v1",
        "task": "KIC-20261208-G1",
        "test_kind": "KINEMATIC_STATE_TEST",
        "description": "Direct qpos initialisation and mj_forward; not actuator tracking or dynamics.",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "model": {
            "reference_arm_urdf": str(arm),
            "reference_gripper_xacro": str(gripper),
            "reference_fingerprint": chain.fingerprint,
            "mujoco_xml": str(xml),
            "mujoco_xml_sha256": _sha256(xml),
            "mujoco_version": mujoco.__version__,
            "urdf_limits": urdf_limits,
            "mujoco_limits": mujoco_limits,
            "intersection_limits": intersection,
        },
        "thresholds": {
            "translation_m": TRANSLATION_TOL_M,
            "orientation_rad": ORIENTATION_TOL_RAD,
            "protocol": "jcheng-simulation/docs/KIC-ACCEPTANCE-PROTOCOL.md",
        },
        "configuration_count": len(configs),
        "link_sample_count": len(all_translation),
        "translation_error": {
            "max_m": max(all_translation) if all_translation else None,
            "mean_m": float(np.mean(all_translation)) if all_translation else None,
            "p95_m": float(np.percentile(all_translation, 95)) if all_translation else None,
            "worst": {"configuration": worst[1], "link": worst[2]} if worst else None,
        },
        "orientation_error": {
            "max_rad": max(all_orientation) if all_orientation else None,
            "mean_rad": float(np.mean(all_orientation)) if all_orientation else None,
            "p95_rad": float(np.percentile(all_orientation, 95)) if all_orientation else None,
        },
        "failure_count": len(failures),
        "failures": failures[:50],
        "verdict": "PASS"
        if all_translation and not failures
        else ("FAIL" if failures else "BLOCKED"),
        "limitations": [
            "The reference FK and the MJCF share the same upstream geometry; agreement verifies conversion/implementation, not physical dimensions.",
            "The MJCF is a checked-in artifact whose generator is absent; only the file hash is evidence.",
            "Limits differ between URDF and MJCF; random samples are restricted to their intersection, which is reported.",
            "No Gazebo result is included in this file.",
        ],
        "configurations": results,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(f"verdict={payload['verdict']} max_t={payload['translation_error']['max_m']} max_r={payload['orientation_error']['max_rad']}")
    return 0 if payload["verdict"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
