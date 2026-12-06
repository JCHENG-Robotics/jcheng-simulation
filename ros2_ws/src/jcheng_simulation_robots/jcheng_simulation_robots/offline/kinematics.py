"""Forward kinematics and numeric IK derived from the in-tree URDF.

Only the kinematic chain between ``base_link`` and ``end_effector_link`` is
read. The chain is parsed from the same ``.urdf.xacro`` the Gazebo plant uses,
so link offsets cannot drift from a hand-copied table. Visual/collision
geometry and ``${...}`` expressions are irrelevant to the joint elements and
are not evaluated.

The solver is position-only. It makes no claim about dynamics, backlash,
servo tracking, contact or calibration.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Mapping, Sequence

Matrix = list[list[float]]
Vec3 = tuple[float, float, float]

_SUPPORTED = {"revolute", "continuous", "prismatic", "fixed"}
_ROOT = "base_link"
_TCP = "end_effector_link"


class KinematicsError(ValueError):
    """The URDF chain or a solver input is invalid."""


@dataclass(frozen=True)
class ChainJoint:
    name: str
    kind: str
    parent: str
    child: str
    origin_xyz: Vec3
    origin_rpy: Vec3
    axis: Vec3
    lower: float | None
    upper: float | None

    @property
    def movable(self) -> bool:
        return self.kind != "fixed"


@dataclass(frozen=True)
class Chain:
    joints: tuple[ChainJoint, ...]
    source: str

    @property
    def movable_names(self) -> tuple[str, ...]:
        return tuple(joint.name for joint in self.joints if joint.movable)


def _link_name(element: ET.Element, tag: str) -> str:
    """URDF stores links as ``<parent link="..."/>`` attributes, not text."""

    child = element.find(tag)
    if child is None:
        raise KinematicsError(f"joint {element.get('name')!r} has no {tag}")
    name = child.get("link")
    if not name:
        raise KinematicsError(f"joint {element.get('name')!r} has an empty {tag}")
    return name


def _floats(text: str | None, default: str, field: str) -> Vec3:
    raw = (text or default).split()
    if len(raw) != 3:
        raise KinematicsError(f"{field}: expected three numbers, got {text!r}")
    try:
        values = tuple(float(value) for value in raw)
    except ValueError as exc:
        raise KinematicsError(f"{field}: non-numeric value in {text!r}") from exc
    if not all(math.isfinite(value) for value in values):
        raise KinematicsError(f"{field}: non-finite value in {text!r}")
    return values  # type: ignore[return-value]


def load_chain(path: str | Path, *, root: str = _ROOT, tip: str = _TCP) -> Chain:
    """Parse the root-to-tip kinematic chain from a URDF/Xacro XML file."""

    source = Path(path)
    tree = ET.parse(source)
    elements = tree.getroot().findall("joint")
    by_child: dict[str, ET.Element] = {}
    for element in elements:
        child = _link_name(element, "child")
        if child in by_child:
            raise KinematicsError(f"more than one joint declares child {child}")
        by_child[child] = element

    reversed_joints: list[ChainJoint] = []
    link = tip
    seen: set[str] = set()
    while link != root:
        if link in seen:
            raise KinematicsError(f"cycle while walking the chain at {link}")
        seen.add(link)
        element = by_child.get(link)
        if element is None:
            raise KinematicsError(f"no joint leads to {link}; tip {tip} is not under {root}")
        kind = element.get("type", "")
        if kind not in _SUPPORTED:
            raise KinematicsError(f"unsupported joint type {kind!r} at {element.get('name')}")
        origin = element.find("origin")
        axis = element.find("axis")
        limit = element.find("limit")
        reversed_joints.append(
            ChainJoint(
                name=element.get("name", ""),
                kind=kind,
                parent=_link_name(element, "parent"),
                child=link,
                origin_xyz=_floats(origin.get("xyz") if origin is not None else None, "0 0 0", "origin xyz"),
                origin_rpy=_floats(origin.get("rpy") if origin is not None else None, "0 0 0", "origin rpy"),
                axis=_floats(axis.get("xyz") if axis is not None else None, "1 0 0", "axis"),
                lower=float(limit.get("lower")) if limit is not None and limit.get("lower") is not None else None,
                upper=float(limit.get("upper")) if limit is not None and limit.get("upper") is not None else None,
            )
        )
        link = _link_name(element, "parent")
        if not link:
            raise KinematicsError("joint without a parent link")

    joints = tuple(reversed(reversed_joints))
    if not any(joint.movable for joint in joints):
        raise KinematicsError("chain has no movable joint")
    return Chain(joints=joints, source=str(source))


def _identity() -> Matrix:
    return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def _multiply(a: Matrix, b: Matrix) -> Matrix:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _translate(x: float, y: float, z: float) -> Matrix:
    matrix = _identity()
    matrix[0][3], matrix[1][3], matrix[2][3] = x, y, z
    return matrix


def _rotate(axis: Vec3, angle: float) -> Matrix:
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    if norm == 0.0:
        raise KinematicsError("rotation axis must be non-zero")
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return [
        [x * x * v + c, x * y * v - z * s, x * z * v + y * s, 0.0],
        [y * x * v + z * s, y * y * v + c, y * z * v - x * s, 0.0],
        [z * x * v - y * s, z * y * v + x * s, z * z * v + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rpy_matrix(rpy: Vec3) -> Matrix:
    roll, pitch, yaw = rpy
    return _multiply(_multiply(_rotate((0.0, 0.0, 1.0), yaw), _rotate((0.0, 1.0, 0.0), pitch)), _rotate((1.0, 0.0, 0.0), roll))


def forward_matrix(chain: Chain, positions: Mapping[str, float], *, enforce_limits: bool = True) -> Matrix:
    """Return the 4x4 root-to-TCP transform.

    ``enforce_limits=False`` is used only by the IK finite-difference Jacobian,
    which must be able to evaluate a hair outside a joint limit.
    """

    matrix = _identity()
    for joint in chain.joints:
        if joint.kind == "fixed":
            value = 0.0
        else:
            if joint.name not in positions:
                raise KinematicsError(f"missing position for {joint.name}")
            value = float(positions[joint.name])
            if not math.isfinite(value):
                raise KinematicsError(f"non-finite position for {joint.name}")
            if enforce_limits and joint.lower is not None and value < joint.lower - 1e-9:
                raise KinematicsError(f"{joint.name}={value} below lower {joint.lower}")
            if enforce_limits and joint.upper is not None and value > joint.upper + 1e-9:
                raise KinematicsError(f"{joint.name}={value} above upper {joint.upper}")
        matrix = _multiply(matrix, _translate(*joint.origin_xyz))
        matrix = _multiply(matrix, _rpy_matrix(joint.origin_rpy))
        if joint.kind in {"revolute", "continuous"}:
            matrix = _multiply(matrix, _rotate(joint.axis, value))
        elif joint.kind == "prismatic":
            matrix = _multiply(matrix, _translate(joint.axis[0] * value, joint.axis[1] * value, joint.axis[2] * value))
    return matrix


def matrix_to_pose(matrix: Matrix) -> tuple[float, float, float, float, float, float]:
    x, y, z = matrix[0][3], matrix[1][3], matrix[2][3]
    pitch = math.asin(max(-1.0, min(1.0, -matrix[2][0])))
    roll = math.atan2(matrix[2][1], matrix[2][2])
    yaw = math.atan2(matrix[1][0], matrix[0][0])
    return (x, y, z, roll, pitch, yaw)


def forward_kinematics(
    chain: Chain, positions: Mapping[str, float], *, enforce_limits: bool = True
) -> tuple[float, float, float, float, float, float]:
    return matrix_to_pose(forward_matrix(chain, positions, enforce_limits=enforce_limits))


def solve_ik(
    chain: Chain,
    target: Sequence[float],
    seed: Mapping[str, float],
    *,
    iterations: int = 120,
    damping: float = 0.02,
) -> tuple[dict[str, float], float]:
    """Position-only damped least-squares IK. Returns ``(positions, error_m)``.

    The seed selects the elbow branch. Joint limits are enforced by clamping;
    an unreachable target converges to the closest reachable point and reports
    a non-zero residual instead of raising.
    """

    if len(target) != 3:
        raise KinematicsError("IK target must be x, y, z")
    names = chain.movable_names
    if not names:
        raise KinematicsError("no movable joints in chain")
    values = [float(seed.get(name, 0.0)) for name in names]
    limits = [(joint.lower, joint.upper) for joint in chain.joints if joint.movable]
    for index, (lower, upper) in enumerate(limits):
        if lower is not None:
            values[index] = max(values[index], lower)
        if upper is not None:
            values[index] = min(values[index], upper)

    goal = (float(target[0]), float(target[1]), float(target[2]))
    best = list(values)
    best_error = float("inf")
    for _ in range(iterations):
        positions = dict(zip(names, values))
        e = [goal[i] - forward_kinematics(chain, positions)[i] for i in range(3)]
        error = math.sqrt(sum(value * value for value in e))
        if error < best_error:
            best_error = error
            best = list(values)
        if error < 1e-6:
            break
        jacobian: list[list[float]] = [[0.0] * len(names) for _ in range(3)]
        delta = 1e-5
        base = forward_kinematics(chain, positions, enforce_limits=False)
        for column, name in enumerate(names):
            bumped = list(values)
            bumped[column] += delta
            fk = forward_kinematics(chain, dict(zip(names, bumped)), enforce_limits=False)
            for row in range(3):
                jacobian[row][column] = (fk[row] - base[row]) / delta
        # J^T (J J^T + lambda I)^-1 e
        jjt = [[sum(jacobian[i][k] * jacobian[j][k] for k in range(len(names))) + (damping if i == j else 0.0) for j in range(3)] for i in range(3)]
        solution = _solve3(jjt, e)
        if solution is None:
            break
        step = [sum(jacobian[row][column] * solution[row] for row in range(3)) for column in range(len(names))]
        for index, name in enumerate(names):
            value = values[index] + step[index]
            lower, upper = limits[index]
            if lower is not None:
                value = max(value, lower)
            if upper is not None:
                value = min(value, upper)
            values[index] = value
    return dict(zip(names, best)), best_error


def _solve3(matrix: list[list[float]], vector: list[float]) -> list[float] | None:
    a = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(a[row][column]))
        if abs(a[pivot][column]) < 1e-12:
            return None
        a[column], a[pivot] = a[pivot], a[column]
        divisor = a[column][column]
        a[column] = [value / divisor for value in a[column]]
        for row in range(3):
            if row == column:
                continue
            factor = a[row][column]
            a[row] = [a[row][i] - factor * a[column][i] for i in range(4)]
    return [a[i][3] for i in range(3)]


def chain_summary(chain: Chain) -> dict[str, object]:
    """JSON-friendly chain identity for execution records."""

    return {
        "source": chain.source,
        "joints": [
            {
                "name": joint.name,
                "kind": joint.kind,
                "parent": joint.parent,
                "child": joint.child,
                "origin_xyz": list(joint.origin_xyz),
                "origin_rpy": list(joint.origin_rpy),
                "axis": list(joint.axis),
                "lower": joint.lower,
                "upper": joint.upper,
            }
            for joint in chain.joints
        ],
    }


def interpolate(start: Mapping[str, float], end: Mapping[str, float], fractions: Iterable[float]) -> list[dict[str, float]]:
    """Linear joint-space interpolation, used for waypoint segments."""

    keys = tuple(start)
    if set(keys) != set(end):
        raise KinematicsError("interpolation endpoints cover different joints")
    out = []
    for fraction in fractions:
        if not 0.0 <= fraction <= 1.0:
            raise KinematicsError("interpolation fraction outside [0, 1]")
        out.append({key: float(start[key]) + (float(end[key]) - float(start[key])) * fraction for key in keys})
    return out
