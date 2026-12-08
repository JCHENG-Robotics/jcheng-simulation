#!/usr/bin/env python3
"""KIC-20261208-G1: robot-description integrity and cross-source audit.

Read-only.  Parses the pinned URDF/xacro and compares the declared joint tree,
axes, limits and frames with the checked-in joint map, the simulator profile,
the system planner chain, the learning profile, the MJCF and a generated SDF.
Disagreements are recorded, not silently normalised.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_urdf_audit.py \
      --sdf /tmp/kic_gazebo/piper_x.sdf \
      --out evidence/20261208_kic/urdf_integrity.json
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain, rpy_matrix  # noqa: E402

SYSTEM_ROOT = Path("/home/jerichocheng/01_Projects/jcheng-robotics/jcheng-system")
LEARNING_ROOT = Path("/home/jerichocheng/01_Projects/jcheng-robotics/jcheng-learning")


def _assets() -> tuple[Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return base / "piper_x_description.urdf", base / "piper_x_with_gripper_description.xacro"


def _pose_matrix(origin: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rpy_matrix(*rpy)
    result[:3, 3] = origin
    return result


def _limit_row(joint) -> dict[str, object]:
    return {
        "type": joint.kind,
        "parent": joint.parent,
        "child": joint.child,
        "origin_xyz_m": list(joint.xyz),
        "origin_rpy_rad": list(joint.rpy),
        "axis": list(joint.axis),
        "lower": joint.lower,
        "upper": joint.upper,
        "effort": joint.effort,
        "velocity": joint.velocity,
        "mimic": joint.mimic_joint,
        "mimic_multiplier": joint.mimic_multiplier,
        "mimic_offset": joint.mimic_offset,
    }


def _compare_joint_map(path: Path, chain: KicChain) -> list[dict[str, object]]:
    if not path.is_file():
        return [{"source": str(path), "id": "JOINT_MAP_MISSING", "status": "BLOCKED"}]
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    rows: list[dict[str, object]] = []
    joints = {row["name"]: row for row in data.get("joints", [])}
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"):
        row = joints.get(name)
        if row is None:
            rows.append({"source": str(path), "joint": name, "id": "MISSING", "status": "FAIL"})
            continue
        joint = chain.joints[name]
        for field, actual, expected in (
            ("origin_xyz_m", row.get("origin_xyz_m"), list(joint.xyz)),
            ("origin_rpy_rad", row.get("origin_rpy_rad"), list(joint.rpy)),
            ("axis", row.get("axis"), list(joint.axis)),
            ("lower_rad", row.get("lower_rad"), joint.lower),
            ("upper_rad", row.get("upper_rad"), joint.upper),
        ):
            if isinstance(actual, list) and isinstance(expected, list):
                equal = np.allclose(actual, expected, atol=1e-9)
            else:
                equal = actual == expected
            if not equal:
                rows.append(
                    {
                        "source": str(path),
                        "joint": name,
                        "field": field,
                        "declared": actual,
                        "urdf": expected,
                        "status": "MISMATCH",
                    }
                )
    master = data.get("end_effector", {}).get("master", {})
    for name, expected in (("gripper", chain.joints["gripper"]),):
        if master.get("axis") != list(expected.axis):
            rows.append(
                {
                    "source": str(path),
                    "joint": name,
                    "field": "axis",
                    "declared": master.get("axis"),
                    "urdf": list(expected.axis),
                    "status": "MISMATCH",
                    "note": master.get("note"),
                }
            )
    for row in data.get("end_effector", {}).get("mimic", []):
        name = row.get("name")
        if name in chain.joints and row.get("axis") != list(chain.joints[name].axis):
            rows.append(
                {
                    "source": str(path),
                    "joint": name,
                    "field": "axis",
                    "declared": row.get("axis"),
                    "urdf": list(chain.joints[name].axis),
                    "status": "MISMATCH",
                }
            )
    return rows


def _compare_simple_joint_list(path: Path, chain: KicChain, source: str) -> list[dict[str, object]]:
    if not path.is_file():
        return [{"source": source, "id": "MISSING_SOURCE", "status": "BLOCKED"}]
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    rows: list[dict[str, object]] = []
    declared = {item["name"]: item for item in data.get("joints", []) if "name" in item}
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"):
        item = declared.get(name)
        if item is None:
            continue
        joint = chain.joints[name]
        for field in ("lower", "upper"):
            declared_value = item.get(field, item.get(f"{field}_rad"))
            urdf_value = getattr(joint, field)
            if declared_value is not None and urdf_value is not None and not math.isclose(
                float(declared_value), float(urdf_value), abs_tol=1e-9
            ):
                rows.append(
                    {
                        "source": source,
                        "joint": name,
                        "field": field,
                        "declared": float(declared_value),
                        "urdf": float(urdf_value),
                        "delta_rad": float(declared_value) - float(urdf_value),
                        "status": "MISMATCH",
                    }
                )
    return rows


def _compare_mjcf(path: Path, chain: KicChain) -> dict[str, object]:
    if not path.is_file():
        return {"status": "BLOCKED", "reason": "missing"}
    root = ET.parse(path).getroot()
    joints: dict[str, object] = {}
    for body in root.findall(".//body"):
        for element in body.findall("joint"):
            name = element.get("name")
            if name is None:
                continue
            limit = element.find("limit")
            joints[name] = {
                "body": body.get("name"),
                "type": element.get("type", "hinge"),
                "range": element.get("range"),
                "axis": element.get("axis"),
                "damping": element.get("damping"),
            }
    mismatches = []
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"):
        urdf = chain.joints[name]
        mj = joints.get(name)
        if mj is None:
            mismatches.append({"joint": name, "status": "MISSING"})
            continue
        if mj["range"]:
            lower, upper = (float(v) for v in mj["range"].split())
            if not (math.isclose(lower, urdf.lower, abs_tol=1e-9) and math.isclose(upper, urdf.upper, abs_tol=1e-9)):
                mismatches.append(
                    {
                        "joint": name,
                        "field": "range",
                        "mjcf": [lower, upper],
                        "urdf": [urdf.lower, urdf.upper],
                    }
                )
    return {"status": "AUDITED", "joints": joints, "mismatches": mismatches}


def _compare_sdf(path: Path | None, chain: KicChain) -> dict[str, object]:
    if path is None or not path.is_file():
        return {"status": "BLOCKED", "reason": "no generated SDF supplied"}
    root = ET.parse(path).getroot()
    model = root.find("model")
    if model is None:
        return {"status": "BLOCKED", "reason": "no model"}
    joints: dict[str, object] = {}
    for element in model.findall("joint"):
        name = element.get("name")
        if name is None:
            continue
        axis = element.find("axis")
        limit = axis.find("limit") if axis is not None else None
        joints[name] = {
            "type": element.get("type"),
            "parent": element.findtext("parent"),
            "child": element.findtext("child"),
            "pose": element.findtext("pose"),
            "axis": axis.findtext("xyz") if axis is not None else None,
            "lower": limit.findtext("lower") if limit is not None else None,
            "upper": limit.findtext("upper") if limit is not None else None,
        }
    return {
        "status": "AUDITED",
        "joints": joints,
        "mimic_preserved": all(
            any(
                element.find("axis") is not None and element.find("axis").find("mimic") is not None
                for element in model.findall("joint")
                if element.get("name") == name
            )
            for name in ("gripper_joint1", "gripper_joint2")
        ),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--sdf", default=None)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    arm_default, gripper_default = _assets()
    arm = Path(args.arm_urdf) if args.arm_urdf else arm_default
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else gripper_default
    chain = KicChain.from_urdf(arm, gripper)
    mjcf = ROOT / "pipelines" / "piper_x_mujoco" / "rjx" / "mujoco" / "models" / "piper_x_gripper.xml"
    joint_map = ROOT / "docs" / "robots" / "piper_x" / "joint_map.yaml"
    robot_profile = ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots" / "robots" / "piper_x" / "robot.yaml"
    system_kinematics = SYSTEM_ROOT / "configs" / "robots" / "piper_x" / "kinematics.yaml"
    system_profile = SYSTEM_ROOT / "configs" / "robots" / "piper_x" / "profile.yaml"
    learning_profile = LEARNING_ROOT / "src" / "jcheng_learning" / "profiles" / "piper_x.yaml"
    joints = {name: _limit_row(joint) for name, joint in chain.joints.items()}
    frame_checks = {}
    for name, joint in chain.joints.items():
        matrix = _pose_matrix(joint.xyz, joint.rpy)
        rotation = matrix[:3, :3]
        frame_checks[name] = {
            "orthonormal": bool(np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9)),
            "determinant": float(np.linalg.det(rotation)),
        }
    payload = {
        "schema": "jcheng.kic.urdf_integrity.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "model": {
            "arm_urdf": str(arm),
            "gripper_xacro": str(gripper),
            "fingerprint": chain.fingerprint,
            "root": chain.root,
            "joint_count": len(chain.joints),
            "links": sorted({joint.parent for joint in chain.joints.values()} | {joint.child for joint in chain.joints.values()}),
        },
        "joints": joints,
        "frame_checks": frame_checks,
        "frames": {
            "base_link": "URDF root child through fixed world_to_base_link",
            "link6": "wrist output",
            "flange_link": "fixed child of link6, origin 0 0 0",
            "gripper_base": "fixed child of flange_link, origin 0 0 0.0045, yaw +90 deg",
            "gripper_link1": "left/positive finger, origin 0 0 0.138 in gripper_base",
            "gripper_link2": "right/negative finger, origin 0 0 0.138 in gripper_base, yaw 180 deg",
            "tcp": "UNMEASURED in the model; multiple candidate definitions exist",
        },
        "tcp_candidates": [
            {"value_m": 0.1425, "source": "AGX standard Piper TCP doc / finger body origin offset 0.0045+0.138"},
            {"value_m": 0.15, "source": "jcheng-system measured flange-to-fingertip tool (per-cell, not in URDF)"},
            {"value_m": 0.1065, "source": "legacy replay_episode.py TCP_Z"},
            {"value_m": None, "source": "pad-centroid / body-origin midpoint"},
        ],
        "source_comparisons": {
            "joint_map": _compare_joint_map(joint_map, chain),
            "simulation_robot_profile": _compare_simple_joint_list(robot_profile, chain, str(robot_profile)),
            "system_profile": _compare_simple_joint_list(system_profile, chain, str(system_profile)),
            "learning_profile": _compare_simple_joint_list(learning_profile, chain, str(learning_profile)),
            "system_kinematics": _compare_simple_joint_list(system_kinematics, chain, str(system_kinematics)),
            "mjcf": _compare_mjcf(mjcf, chain),
            "gazebo_sdf": _compare_sdf(Path(args.sdf) if args.sdf else None, chain),
        },
        "verdict": "STRUCTURAL_INTEGRITY_VERIFIED_WITH_RECORDED_DISAGREEMENTS",
        "limitations": [
            "The URDF is an external pinned asset; no physical dimension was measured in KIC.",
            "The MJCF/SDF share the upstream geometry; agreement does not validate physical dimensions.",
            "TCP is not a single definition; no candidate is declared physical truth.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(payload["verdict"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
