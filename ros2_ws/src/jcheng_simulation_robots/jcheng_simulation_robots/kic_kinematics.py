"""Independent ROS-free reference forward kinematics for KIC-20261208-G1.

This module intentionally does not use MuJoCo, Gazebo, ROS or the runtime
``jcheng_system_core.kinematics`` code.  It parses the pinned URDF/xacro XML
directly so it can serve as a third implementation when comparing a model
against itself.  It is diagnostic code only: it has no motion authority and no
device access.
"""

from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping, Sequence

import numpy as np

XACRO_INCLUDE = "{http://www.ros.org/wiki/xacro}include"


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll/pitch/yaw: ``Rz(yaw) @ Ry(pitch) @ Rx(roll)``."""

    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def axis_angle_matrix(axis: Sequence[float], angle: float) -> np.ndarray:
    vector = np.asarray(axis, dtype=np.float64)
    norm = float(np.linalg.norm(vector))
    if norm == 0.0:
        raise ValueError("joint axis must be non-zero")
    x, y, z = vector / norm
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    return np.asarray(
        [
            [x * x * one_c + c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, y * y * one_c + c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, z * z * one_c + c],
        ],
        dtype=np.float64,
    )


def homogeneous(rotation: np.ndarray | None = None, translation: Sequence[float] = (0, 0, 0)) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    if rotation is not None:
        result[:3, :3] = np.asarray(rotation, dtype=np.float64)
    result[:3, 3] = np.asarray(translation, dtype=np.float64)
    return result


def translation_error(reference: np.ndarray, actual: np.ndarray) -> float:
    return float(np.linalg.norm(np.asarray(reference)[:3, 3] - np.asarray(actual)[:3, 3]))


def orientation_error(reference: np.ndarray, actual: np.ndarray) -> float:
    relative = np.asarray(reference)[:3, :3].T @ np.asarray(actual)[:3, :3]
    value = (float(np.trace(relative)) - 1.0) / 2.0
    return float(math.acos(max(-1.0, min(1.0, value))))


@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float | None
    upper: float | None
    effort: float | None
    velocity: float | None
    mimic_joint: str | None = None
    mimic_multiplier: float = 1.0
    mimic_offset: float = 0.0

    @property
    def movable(self) -> bool:
        return self.kind in {"revolute", "continuous", "prismatic"}


def _floats(text: str | None, default: Sequence[float]) -> tuple[float, ...]:
    if text is None:
        return tuple(default)
    return tuple(float(item) for item in text.split())


def _parse_joint(element: ET.Element) -> Joint:
    name = element.get("name") or ""
    kind = element.get("type") or ""
    parent = element.find("parent")
    child = element.find("child")
    if parent is None or child is None:
        raise ValueError(f"joint {name!r} has no parent/child")
    origin = element.find("origin")
    xyz = _floats(origin.get("xyz") if origin is not None else None, (0.0, 0.0, 0.0))
    rpy = _floats(origin.get("rpy") if origin is not None else None, (0.0, 0.0, 0.0))
    axis_element = element.find("axis")
    axis = _floats(axis_element.get("xyz") if axis_element is not None else None, (1.0, 0.0, 0.0))
    limit = element.find("limit")
    lower = float(limit.get("lower")) if limit is not None and limit.get("lower") is not None else None
    upper = float(limit.get("upper")) if limit is not None and limit.get("upper") is not None else None
    effort = float(limit.get("effort")) if limit is not None and limit.get("effort") is not None else None
    velocity = float(limit.get("velocity")) if limit is not None and limit.get("velocity") is not None else None
    mimic = element.find("mimic")
    return Joint(
        name=name,
        kind=kind,
        parent=parent.get("link") or "",
        child=child.get("link") or "",
        xyz=(xyz[0], xyz[1], xyz[2]),
        rpy=(rpy[0], rpy[1], rpy[2]),
        axis=(axis[0], axis[1], axis[2]),
        lower=lower,
        upper=upper,
        effort=effort,
        velocity=velocity,
        mimic_joint=mimic.get("joint") if mimic is not None else None,
        mimic_multiplier=float(mimic.get("multiplier", "1")) if mimic is not None else 1.0,
        mimic_offset=float(mimic.get("offset", "0")) if mimic is not None else 0.0,
    )


def _fingerprint(paths: Iterable[Path]) -> str:
    digest = hashlib.sha256()
    for path in sorted(paths):
        digest.update(path.name.encode("utf-8"))
        digest.update(b"\0")
        digest.update(path.read_bytes())
    return "sha256:" + digest.hexdigest()


class KicChain:
    """A parsed URDF tree with independent forward kinematics."""

    def __init__(self, joints: Mapping[str, Joint], *, source_paths: Sequence[Path] = ()) -> None:
        self.joints = dict(joints)
        self.source_paths = tuple(Path(path) for path in source_paths)
        self.fingerprint = _fingerprint(self.source_paths) if self.source_paths else None
        children = {joint.child for joint in self.joints.values()}
        roots = sorted({joint.parent for joint in self.joints.values()} - children)
        if len(roots) != 1:
            raise ValueError(f"expected one root link, found {roots}")
        self.root = roots[0]
        self._by_parent: dict[str, list[Joint]] = {}
        for joint in self.joints.values():
            self._by_parent.setdefault(joint.parent, []).append(joint)
        for siblings in self._by_parent.values():
            siblings.sort(key=lambda joint: joint.name)
        self._validate_tree()

    @classmethod
    def from_urdf(
        cls,
        arm_urdf: str | Path,
        gripper_xacro: str | Path | None = None,
    ) -> "KicChain":
        paths = [Path(arm_urdf)]
        if gripper_xacro is not None:
            paths.append(Path(gripper_xacro))
        joints: dict[str, Joint] = {}
        for path in paths:
            root = ET.parse(path).getroot()
            for element in root.findall("joint"):
                joint = _parse_joint(element)
                if joint.name in joints:
                    raise ValueError(f"duplicate joint {joint.name!r} across {paths}")
                joints[joint.name] = joint
        return cls(joints, source_paths=paths)

    def _validate_tree(self) -> None:
        seen: set[str] = set()

        def visit(link: str) -> None:
            if link in seen:
                raise ValueError(f"cycle or duplicate link at {link!r}")
            seen.add(link)
            for joint in self._by_parent.get(link, []):
                visit(joint.child)

        visit(self.root)
        all_links = {self.root} | {joint.child for joint in self.joints.values()}
        if seen != all_links:
            raise ValueError(f"unreachable links: {sorted(all_links - seen)}")

    def resolve_configuration(self, values: Mapping[str, float]) -> dict[str, float]:
        resolved: dict[str, float] = {}
        for name, joint in self.joints.items():
            if not joint.movable:
                continue
            if joint.mimic_joint is None:
                resolved[name] = float(values.get(name, 0.0))
        pending = [joint for joint in self.joints.values() if joint.movable and joint.mimic_joint]
        # A chain declared in reverse dependency order needs one pass per link;
        # bound the passes by the original pending count, not the shrinking one,
        # so declaration order cannot reject a resolvable chain.
        max_passes = len(pending) + 1
        guard = 0
        while pending:
            guard += 1
            if guard > max_passes:
                raise ValueError("unresolved mimic chain")
            remaining: list[Joint] = []
            for joint in pending:
                assert joint.mimic_joint is not None
                if joint.mimic_joint not in resolved:
                    remaining.append(joint)
                    continue
                resolved[joint.name] = (
                    joint.mimic_multiplier * resolved[joint.mimic_joint] + joint.mimic_offset
                )
            if len(remaining) == len(pending):
                raise ValueError(f"unresolved mimic joints: {[joint.name for joint in pending]}")
            pending = remaining
        return resolved

    def forward(
        self,
        values: Mapping[str, float],
        *,
        base_pose: np.ndarray | None = None,
    ) -> dict[str, np.ndarray]:
        """Return every link pose in the root (``base_link``) frame."""

        q = self.resolve_configuration(values)
        poses: dict[str, np.ndarray] = {self.root: np.eye(4) if base_pose is None else np.asarray(base_pose, dtype=np.float64)}
        for link in self._walk_links():
            for joint in self._by_parent.get(link, []):
                origin = homogeneous(rpy_matrix(*joint.rpy), joint.xyz)
                if joint.kind in {"revolute", "continuous"}:
                    motion = homogeneous(axis_angle_matrix(joint.axis, q[joint.name]))
                elif joint.kind == "prismatic":
                    motion = homogeneous(translation=np.asarray(joint.axis) * q[joint.name])
                else:
                    motion = np.eye(4)
                poses[joint.child] = poses[link] @ origin @ motion
        return poses

    def _walk_links(self) -> list[str]:
        order: list[str] = []
        queue = [self.root]
        while queue:
            link = queue.pop(0)
            order.append(link)
            queue.extend(joint.child for joint in self._by_parent.get(link, []))
        return order

    def limits(self) -> dict[str, dict[str, float | None]]:
        return {
            joint.name: {
                "lower": joint.lower,
                "upper": joint.upper,
                "effort": joint.effort,
                "velocity": joint.velocity,
                "type": joint.kind,
            }
            for joint in self.joints.values()
        }

    def joint_names(self, *, movable_only: bool = True) -> tuple[str, ...]:
        return tuple(
            joint.name
            for joint in self.joints.values()
            if joint.movable or not movable_only
        )

    def gripper_observation(self, poses: Mapping[str, np.ndarray]) -> dict[str, object]:
        """Define opening from finger-origin separation, not actuator command.

        The URDF places both finger bodies at ``gripper_base + (0,0,0.138)``;
        their forward translations are opposite, so the Euclidean distance
        between the two finger origins equals the master ``gripper`` joint
        value.  The MJCF contact boxes are centred on those origins and their
        inner faces are at the origins, so this is also the modelled pad-face
        gap.  It is not a measured physical opening.
        """

        if "gripper_link1" not in poses or "gripper_link2" not in poses:
            return {"available": False, "reason": "gripper finger links absent"}
        p1 = poses["gripper_link1"][:3, 3]
        p2 = poses["gripper_link2"][:3, 3]
        centre = (p1 + p2) / 2.0
        return {
            "available": True,
            "finger_origin_separation_m": float(np.linalg.norm(p1 - p2)),
            "centre_m": [float(value) for value in centre],
            "left_origin_m": [float(value) for value in p1],
            "right_origin_m": [float(value) for value in p2],
            "definition": "Euclidean distance between gripper_link1 and gripper_link2 origins",
            "physical_calibration": "NO",
        }


def deterministic_configurations(chain: KicChain) -> dict[str, dict[str, float]]:
    """Fixed, reproducible diagnostic configurations (no random search)."""

    lower: dict[str, float] = {}
    upper: dict[str, float] = {}
    for name, info in chain.limits().items():
        if info["lower"] is None or info["upper"] is None:
            continue
        lower[name] = float(info["lower"])
        upper[name] = float(info["upper"])
    arm = [name for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6") if name in lower]
    midpoint = {name: (lower[name] + upper[name]) / 2.0 for name in arm}
    configs: dict[str, dict[str, float]] = {
        "zero": {name: 0.0 for name in chain.joint_names()},
        "midpoint": dict(midpoint),
        "home_candidate": {
            "joint1": 0.0,
            "joint2": midpoint.get("joint2", 0.0),
            "joint3": midpoint.get("joint3", 0.0),
            "joint4": 0.0,
            "joint5": 0.0,
            "joint6": 0.0,
            "gripper": 0.05,
        },
    }
    for name in arm:
        span = max(upper[name] - lower[name], 1e-6)
        step = min(0.2, span / 4.0)
        base = midpoint.copy()
        plus = dict(base)
        minus = dict(base)
        plus[name] = min(upper[name], base[name] + step)
        minus[name] = max(lower[name], base[name] - step)
        configs[f"single_plus_{name}"] = {**plus, "gripper": 0.05}
        configs[f"single_minus_{name}"] = {**minus, "gripper": 0.05}
        near_lower = base.copy()
        near_upper = base.copy()
        near_lower[name] = lower[name] + 1e-4
        near_upper[name] = upper[name] - 1e-4
        configs[f"near_lower_{name}"] = {**near_lower, "gripper": 0.05}
        configs[f"near_upper_{name}"] = {**near_upper, "gripper": 0.05}
    configs["joint6_zero_branch"] = {
        "joint1": 0.0,
        "joint2": midpoint.get("joint2", 0.0),
        "joint3": midpoint.get("joint3", 0.0),
        "joint4": 0.0,
        "joint5": 0.0,
        "joint6": 0.0,
        "gripper": 0.05,
    }
    configs["joint6_minus_half_pi_branch"] = {
        **configs["joint6_zero_branch"],
        "joint6": -math.pi / 2.0,
    }
    for opening in (0.0, 0.025, 0.05, 0.075, 0.1):
        config = dict(midpoint)
        config["gripper"] = opening
        configs[f"gripper_{int(round(opening * 1000)):03d}mm"] = config
    return configs
