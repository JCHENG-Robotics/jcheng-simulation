#!/usr/bin/env python3
"""KIC-20261208-G1: Gazebo SDF conversion consistency.

This script runs the real Gazebo/SDFormat converter (``gz sdf -p``) on the
pinned URDF, then evaluates the converted SDF joint tree with an independent
FK and compares it to the URDF reference.  It is a model-conversion test, not
a Gazebo runtime-state test; the report labels that boundary explicitly.

Usage (ROS Jazzy sourced):
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_gazebo_consistency.py \
      --out evidence/20261208_kic/gazebo_consistency.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import (  # noqa: E402
    KicChain,
    axis_angle_matrix,
    deterministic_configurations,
    homogeneous,
    orientation_error,
    rpy_matrix,
    translation_error,
)
from jcheng_simulation_robots.model import ensure_inertials  # noqa: E402

TRANSLATION_TOL_M = 1e-4
ORIENTATION_TOL_RAD = 1e-4
LINKS = ("link1", "link2", "link3", "link4", "link5", "link6", "gripper_link1", "gripper_link2")


@dataclass(frozen=True)
class SdfJoint:
    name: str
    kind: str
    parent: str
    child: str
    pose: tuple[float, float, float, float, float, float]
    axis: tuple[float, float, float]
    lower: float | None
    upper: float | None
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0


def _pose(text: str | None) -> tuple[float, ...]:
    return tuple(float(value) for value in (text or "0 0 0 0 0 0").split())


def _parse_sdf(path: Path) -> tuple[dict[str, SdfJoint], str]:
    root = ET.parse(path).getroot()
    model = root.find("model")
    if model is None:
        raise ValueError(f"{path}: no <model>")
    model_name = model.get("name") or ""
    joints: dict[str, SdfJoint] = {}
    for element in model.findall("joint"):
        name = element.get("name") or ""
        pose_element = element.find("pose")
        parent = element.findtext("parent") or ""
        child = element.findtext("child") or ""
        axis_element = element.find("axis")
        axis = tuple(
            float(value)
            for value in ((axis_element.findtext("xyz") if axis_element is not None else None) or "1 0 0").split()
        )
        limit = axis_element.find("limit") if axis_element is not None else None
        lower = float(limit.findtext("lower")) if limit is not None and limit.findtext("lower") is not None else None
        upper = float(limit.findtext("upper")) if limit is not None and limit.findtext("upper") is not None else None
        mimic = axis_element.find("mimic") if axis_element is not None else None
        joints[name] = SdfJoint(
            name=name,
            kind=element.get("type") or "",
            parent=parent,
            child=child,
            pose=_pose(pose_element.text if pose_element is not None else None),
            axis=(axis[0], axis[1], axis[2]),
            lower=lower,
            upper=upper,
            mimic_joint=mimic.get("joint") if mimic is not None else None,
            mimic_multiplier=float(mimic.findtext("multiplier", "1")) if mimic is not None else 1.0,
        )
    return joints, model_name


class SdfChain:
    def __init__(self, joints: dict[str, SdfJoint], model_name: str) -> None:
        self.joints = joints
        self.model_name = model_name
        children = {joint.child for joint in joints.values()}
        roots = sorted({joint.parent for joint in joints.values()} - children)
        if len(roots) != 1:
            raise ValueError(f"expected one SDF root, got {roots}")
        self.root = roots[0]
        self._by_parent: dict[str, list[SdfJoint]] = {}
        for joint in joints.values():
            self._by_parent.setdefault(joint.parent, []).append(joint)
        for siblings in self._by_parent.values():
            siblings.sort(key=lambda joint: joint.name)

    def forward(self, values: dict[str, float]) -> dict[str, np.ndarray]:
        q = dict(values)
        changed = True
        while changed:
            changed = False
            for joint in self.joints.values():
                if joint.mimic_joint and joint.name not in q and joint.mimic_joint in q:
                    q[joint.name] = joint.mimic_multiplier * q[joint.mimic_joint]
                    changed = True
        poses = {self.root: np.eye(4)}
        for parent in self._walk():
            for joint in self._by_parent.get(parent, []):
                x, y, z, roll, pitch, yaw = joint.pose
                origin = homogeneous(rpy_matrix(roll, pitch, yaw), (x, y, z))
                if joint.kind in {"revolute", "continuous"}:
                    motion = homogeneous(axis_angle_matrix(joint.axis, q.get(joint.name, 0.0)))
                elif joint.kind == "prismatic":
                    motion = homogeneous(translation=np.asarray(joint.axis) * q.get(joint.name, 0.0))
                else:
                    motion = np.eye(4)
                poses[joint.child] = poses[parent] @ origin @ motion
        return poses

    def _walk(self) -> list[str]:
        order: list[str] = []
        queue = [self.root]
        while queue:
            link = queue.pop(0)
            order.append(link)
            queue.extend(joint.child for joint in self._by_parent.get(link, []))
        return order


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdf", default=None, help="pre-generated SDF; otherwise run xacro + gz sdf")
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--work-dir", default="/tmp/kic_gazebo")
    parser.add_argument("--samples", type=int, default=300)
    parser.add_argument("--seed", type=int, default=20261208)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    asset_root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = asset_root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    arm = Path(args.arm_urdf) if args.arm_urdf else base / "piper_x_description.urdf"
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else base / "piper_x_with_gripper_description.xacro"
    work = Path(args.work_dir)
    work.mkdir(parents=True, exist_ok=True)
    if args.sdf:
        sdf_path = Path(args.sdf)
        conversion_commands: list[str] = []
    else:
        xacro = shutil.which("xacro")
        gz = shutil.which("gz")
        if xacro is None or gz is None:
            print("xacro/gz not on PATH; source /opt/ros/jazzy/setup.bash", file=sys.stderr)
            return 2
        raw_urdf = work / "piper_x_vendor.urdf"
        norm_urdf = work / "piper_x_normalized.urdf"
        generated_sdf = work / "piper_x.sdf"
        env = dict(os.environ)
        prefix = str(asset_root / "piper_x" / "prefix")
        env["AMENT_PREFIX_PATH"] = prefix + os.pathsep + env.get("AMENT_PREFIX_PATH", "")
        conversion_commands = [
            f"xacro {gripper} > {raw_urdf}",
            "python: ensure_inertials(raw_urdf) -> normalized_urdf",
            f"gz sdf -p {norm_urdf} > {generated_sdf}",
        ]
        subprocess.run([xacro, str(gripper)], check=True, stdout=raw_urdf.open("w"), env=env)
        text = raw_urdf.read_text(encoding="utf-8")
        text, inserted = ensure_inertials(text)
        norm_urdf.write_text(text, encoding="utf-8")
        subprocess.run([gz, "sdf", "-p", str(norm_urdf)], check=True, stdout=generated_sdf.open("w"), env=env)
        sdf_path = generated_sdf
        conversion_note = {"inserted_inertials": inserted}
    if "conversion_note" not in locals():
        conversion_note = {"inserted_inertials": []}
    if not sdf_path.is_file():
        print(f"missing SDF {sdf_path}", file=sys.stderr)
        return 2
    chain = KicChain.from_urdf(arm, gripper)
    sdf_joints, model_name = _parse_sdf(sdf_path)
    sdf_chain = SdfChain(sdf_joints, model_name)
    configs = deterministic_configurations(chain)
    # Restrict random samples to the SDF's own limits as well.
    intersection: dict[str, tuple[float, float]] = {}
    for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"):
        urdf = chain.limits()[name]
        sdf = sdf_joints[name]
        assert urdf["lower"] is not None and urdf["upper"] is not None
        assert sdf.lower is not None and sdf.upper is not None
        intersection[name] = (max(float(urdf["lower"]), sdf.lower), min(float(urdf["upper"]), sdf.upper))
    rng = np.random.default_rng(args.seed)
    for index in range(args.samples):
        values = {name: float(rng.uniform(*bounds)) for name, bounds in intersection.items()}
        values["gripper"] = float(rng.uniform(0.0, 0.1))
        configs[f"random_{index:04d}"] = values
    all_t: list[float] = []
    all_r: list[float] = []
    failures: list[dict[str, object]] = []
    worst: tuple[float, str, str] | None = None
    results: dict[str, object] = {}
    for name, values in configs.items():
        reference = chain.forward(values)
        converted = sdf_chain.forward(values)
        item = {"q": {key: float(value) for key, value in sorted(values.items())}, "links": {}}
        for link in LINKS:
            if link not in converted:
                failures.append({"configuration": name, "link": link, "reason": "SDF link missing"})
                continue
            et = translation_error(reference[link], converted[link])
            er = orientation_error(reference[link], converted[link])
            all_t.append(et)
            all_r.append(er)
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
        results[name] = item
    payload = {
        "schema": "jcheng.kic.engine_consistency.v1",
        "task": "KIC-20261208-G1",
        "test_kind": "URDF_TO_SDF_CONVERSION",
        "description": (
            "Real Gazebo/SDFormat converter output, evaluated with independent FK. "
            "This is not a Gazebo runtime simulation-state test."
        ),
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "conversion_commands": conversion_commands,
        "conversion_note": conversion_note,
        "model": {
            "reference_arm_urdf": str(arm),
            "reference_gripper_xacro": str(gripper),
            "reference_fingerprint": chain.fingerprint,
            "sdf": str(sdf_path),
            "sdf_sha256": _sha256(sdf_path),
            "sdf_model_name": model_name,
            "sdf_joints": {
                name: {
                    "type": joint.kind,
                    "parent": joint.parent,
                    "child": joint.child,
                    "pose": joint.pose,
                    "axis": joint.axis,
                    "lower": joint.lower,
                    "upper": joint.upper,
                    "mimic": joint.mimic_joint,
                    "mimic_multiplier": joint.mimic_multiplier,
                }
                for name, joint in sdf_joints.items()
            },
            "intersection_limits": intersection,
        },
        "thresholds": {
            "translation_m": TRANSLATION_TOL_M,
            "orientation_rad": ORIENTATION_TOL_RAD,
            "protocol": "jcheng-simulation/docs/KIC-ACCEPTANCE-PROTOCOL.md",
        },
        "configuration_count": len(configs),
        "link_sample_count": len(all_t),
        "translation_error": {
            "max_m": max(all_t) if all_t else None,
            "mean_m": float(np.mean(all_t)) if all_t else None,
            "p95_m": float(np.percentile(all_t, 95)) if all_t else None,
            "worst": {"configuration": worst[1], "link": worst[2]} if worst else None,
        },
        "orientation_error": {
            "max_rad": max(all_r) if all_r else None,
            "mean_rad": float(np.mean(all_r)) if all_r else None,
            "p95_rad": float(np.percentile(all_r, 95)) if all_r else None,
        },
        "failure_count": len(failures),
        "failures": failures[:50],
        "verdict": "PASS" if all_t and not failures else ("FAIL" if failures else "BLOCKED"),
        "limitations": [
            "The converter output shares the same upstream geometry as the reference FK; this verifies conversion and implementation, not physical dimensions.",
            "No Gazebo physics/runtime state was read. Runtime equivalence remains a separate gate.",
            "The SDF was generated after inserting a 1 g placeholder inertial into geometry-less links, matching the existing plant normalisation.",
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
