"""Deterministic cell task: pick, transfer, insert, retreat.

The task is a sequencing and envelope test, not a contact simulation. It uses
URDF FK/IK for waypoints, a binary grasp model and an explicit insertion
aperture. Failures are first-class outcomes: an occluded target, an unreachable
waypoint, a missed grasp and a missed insertion all terminate with a stable
reason code instead of an exception.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from typing import Any, Mapping

from ..profile import Profile
from .backends import OfflineBackend
from .kinematics import Chain, forward_kinematics, solve_ik
from .perturb import SampledPerturbation, perceived_object_center, perturbed_object_center
from .scene import CellScene
from .types import Observation

DT_S = 0.02
MAX_JOINT_STEP_RAD = 0.04
SETTLE_TOL_RAD = 0.01
SETTLE_STEPS = 120
GRASP_TOL_M = 0.025
GRIPPER_OPEN = 0.0
GRIPPER_CLOSED = -1.0


class TaskError(RuntimeError):
    """A task input is malformed (not a task failure)."""


@dataclass
class TaskResult:
    success: bool
    reason: str
    backend: str
    level: str
    steps: int
    sim_time_s: float
    object_center_m: tuple[float, float, float] | None
    target_center_m: tuple[float, float, float]
    placement_error_m: float | None
    grasped: bool
    inserted: bool
    faults: tuple[str, ...] = ()
    trace: list[dict[str, Any]] = field(default_factory=list)
    waypoint_count: int = 0
    max_ik_residual_m: float = 0.0

    def summary(self) -> dict[str, Any]:
        data = asdict(self)
        data.pop("trace", None)
        return data


def _distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def _attach_offset(tcp: tuple[float, float, float], object_center: tuple[float, float, float]) -> tuple[float, float, float]:
    return tuple(object_center[i] - tcp[i] for i in range(3))  # type: ignore[return-value]


def _slot_aperture(scene: CellScene, clearance_delta: float) -> tuple[float, float]:
    half_y = scene.shelf_slot_size_xyz[1] / 2.0 - scene.object_start.size_xyz[1] / 2.0 - clearance_delta
    half_z = scene.shelf_slot_size_xyz[2] / 2.0 - scene.object_start.size_xyz[2] / 2.0 - clearance_delta
    return (max(0.0, half_y), max(0.0, half_z))


def _arm_limits(profile: Profile, chain: Chain) -> dict[str, tuple[float | None, float | None]]:
    by_name = {joint.name: joint for joint in profile.joints}
    out: dict[str, tuple[float | None, float | None]] = {}
    for name in chain.movable_names:
        spec = by_name.get(name)
        if spec is None:
            out[name] = (None, None)
        else:
            out[name] = (spec.lower, spec.upper)
    return out


def _solve_waypoint(
    chain: Chain, profile: Profile, target: tuple[float, float, float], seed: Mapping[str, float]
) -> tuple[dict[str, float], float]:
    solution, residual = solve_ik(chain, target, seed)
    limits = _arm_limits(profile, chain)
    clamped = {}
    for name, value in solution.items():
        lower, upper = limits[name]
        if lower is not None:
            value = max(value, lower)
        if upper is not None:
            value = min(value, upper)
        clamped[name] = value
    return clamped, residual


def run_cell_task(
    backend: OfflineBackend,
    scene: CellScene,
    profile: Profile,
    chain: Chain,
    sample: SampledPerturbation,
    *,
    dt_s: float = DT_S,
    max_steps: int = 6000,
) -> TaskResult:
    """Run the pick-transfer-insert sequence on an offline backend."""

    if dt_s <= 0.0:
        raise TaskError("dt_s must be > 0")
    if max_steps < 1:
        raise TaskError("max_steps must be >= 1")
    scene.validate()

    true_object = perturbed_object_center(scene, sample)
    occluded = sample.occlusion_probability > 0.0 and _occluded(sample)
    perceived = perceived_object_center(scene, sample, occluded=occluded)
    target = scene.shelf_slot_center_xyz
    aperture_y, aperture_z = _slot_aperture(scene, sample.slot_clearance_delta_m)

    trace: list[dict[str, Any]] = []
    faults: list[str] = []
    steps = 0
    max_residual = 0.0
    grasped = False
    inserted = False

    def record(observation: Observation, phase: str, gripper: float, extra: dict[str, Any] | None = None) -> None:
        if len(trace) < 4000:
            entry: dict[str, Any] = {
                "step": steps,
                "t_s": round(observation.t_s, 6),
                "phase": phase,
                "gripper": gripper,
                "tcp_pose": [round(value, 6) for value in observation.tcp_pose],
                "valid": observation.valid,
                "faults": list(observation.faults),
            }
            if extra:
                entry.update(extra)
            trace.append(entry)

    def command(arm: Mapping[str, float], gripper: float, phase: str, extra: dict[str, Any] | None = None) -> Observation:
        nonlocal steps
        if steps >= max_steps:
            raise _BudgetExceeded()
        targets = {**arm, "r_joint": gripper}
        observation = backend.step(targets, dt_s)
        steps += 1
        if not observation.valid:
            faults.extend(observation.faults)
        record(observation, phase, gripper, extra)
        return observation

    def move_to(
        waypoint: Mapping[str, float],
        gripper: float,
        phase: str,
        *,
        current: Mapping[str, float],
        extra: dict[str, Any] | None = None,
    ) -> Observation:
        deltas = [abs(float(waypoint[name]) - float(current[name])) for name in waypoint]
        count = max(2, math.ceil(max(deltas) / MAX_JOINT_STEP_RAD))
        observation = backend.observe()
        for index in range(1, count + 1):
            fraction = index / count
            arm = {
                name: float(current[name]) + (float(waypoint[name]) - float(current[name])) * fraction
                for name in waypoint
            }
            observation = command(arm, gripper, phase, extra)
        for _ in range(SETTLE_STEPS):
            error = max(
                abs(float(waypoint[name]) - float(observation.positions.get(name, 0.0)))
                for name in waypoint
            )
            if error <= SETTLE_TOL_RAD:
                break
            observation = command(waypoint, gripper, phase, extra)
        return observation

    def fail(reason: str, observation: Observation | None, object_center: tuple[float, float, float] | None) -> TaskResult:
        error = _distance(object_center, target) if object_center is not None else None
        return TaskResult(
            success=False,
            reason=reason,
            backend=backend.info.name,
            level=backend.info.level,
            steps=steps,
            sim_time_s=steps * dt_s,
            object_center_m=object_center,
            target_center_m=target,
            placement_error_m=error,
            grasped=grasped,
            inserted=inserted,
            faults=tuple(sorted(set(faults))),
            trace=trace,
            max_ik_residual_m=max_residual,
        )

    if perceived is None:
        observation = backend.observe()
        record(observation, "perception", GRIPPER_OPEN)
        return fail("target_not_perceived", observation, None)

    try:
        observation = backend.observe()
        current = {name: float(observation.positions.get(name, 0.0)) for name in chain.movable_names}
        home = _solve_waypoint(chain, profile, (0.12, 0.0, 0.30), current)
        max_residual = max(max_residual, home[1])
        if home[1] > 0.01:
            return fail("home_unreachable", observation, None)
        current = home[0]
        observation = move_to(current, GRIPPER_OPEN, "home", current=current)

        pre_grasp = _solve_waypoint(chain, profile, (perceived[0], perceived[1], perceived[2] + 0.06), current)
        max_residual = max(max_residual, pre_grasp[1])
        if pre_grasp[1] > 0.01:
            return fail("pre_grasp_unreachable", observation, None)
        observation = move_to(pre_grasp[0], GRIPPER_OPEN, "pre_grasp", current=current)
        current = pre_grasp[0]

        grasp_pose = _solve_waypoint(chain, profile, perceived, current)
        max_residual = max(max_residual, grasp_pose[1])
        if grasp_pose[1] > 0.01:
            return fail("grasp_unreachable", observation, None)
        observation = move_to(grasp_pose[0], GRIPPER_OPEN, "grasp_approach", current=current)
        current = grasp_pose[0]

        # Close over 20 steps, then test the grasp against the true object.
        for index in range(20):
            value = GRIPPER_OPEN + (GRIPPER_CLOSED - GRIPPER_OPEN) * (index + 1) / 20.0
            observation = command(current, value, "grasp_close")
        tcp = observation.tcp_pose[:3]
        grasp_error = _distance(tcp, true_object)
        if grasp_error > GRASP_TOL_M:
            return fail("grasp_missed", observation, true_object)
        grasped = True
        # The grasp-pose assumption is applied as a slip in the gripper: the
        # object rides at the attach offset plus this seeded lateral error.
        offset = _attach_offset(tcp, true_object)
        offset = (offset[0], offset[1] + sample.grasp_offset_m, offset[2])

        lift = _solve_waypoint(chain, profile, (perceived[0], perceived[1], perceived[2] + 0.06), current)
        max_residual = max(max_residual, lift[1])
        if lift[1] > 0.01:
            return fail("lift_unreachable", observation, true_object)
        observation = move_to(lift[0], GRIPPER_CLOSED, "lift", current=current)
        current = lift[0]
        object_center = tuple(observation.tcp_pose[i] + offset[i] for i in range(3))

        above_slot = _solve_waypoint(chain, profile, (target[0], target[1], target[2] + 0.06), current)
        max_residual = max(max_residual, above_slot[1])
        if above_slot[1] > 0.01:
            return fail("slot_unreachable", observation, object_center)
        observation = move_to(above_slot[0], GRIPPER_CLOSED, "transfer", current=current)
        current = above_slot[0]
        object_center = tuple(observation.tcp_pose[i] + offset[i] for i in range(3))

        insert = _solve_waypoint(chain, profile, target, current)
        max_residual = max(max_residual, insert[1])
        if insert[1] > 0.01:
            return fail("insert_unreachable", observation, object_center)
        observation = move_to(insert[0], GRIPPER_CLOSED, "insert", current=current)
        current = insert[0]
        object_center = tuple(observation.tcp_pose[i] + offset[i] for i in range(3))

        for index in range(20):
            value = GRIPPER_CLOSED + (GRIPPER_OPEN - GRIPPER_CLOSED) * (index + 1) / 20.0
            observation = command(current, value, "release")
        released_center = tuple(observation.tcp_pose[i] + offset[i] for i in range(3))
        error = _distance(released_center, target)
        lateral = abs(released_center[1] - target[1])
        vertical = abs(released_center[2] - target[2])
        longitudinal = abs(released_center[0] - target[0])
        aperture_x = max(
            0.0,
            scene.shelf_slot_size_xyz[0] / 2.0
            - scene.object_start.size_xyz[0] / 2.0
            - sample.slot_clearance_delta_m,
        )
        if lateral > aperture_y or vertical > aperture_z or longitudinal > aperture_x:
            return fail("insertion_missed", observation, released_center)
        inserted = True

        retreat = _solve_waypoint(chain, profile, (target[0], target[1], target[2] + 0.06), current)
        max_residual = max(max_residual, retreat[1])
        observation = move_to(retreat[0], GRIPPER_OPEN, "retreat", current=current)
        current = retreat[0]
        final_home = _solve_waypoint(chain, profile, (0.12, 0.0, 0.30), current)
        observation = move_to(final_home[0], GRIPPER_OPEN, "home_final", current=current)

        return TaskResult(
            success=True,
            reason="inserted",
            backend=backend.info.name,
            level=backend.info.level,
            steps=steps,
            sim_time_s=steps * dt_s,
            object_center_m=released_center,
            target_center_m=target,
            placement_error_m=error,
            grasped=True,
            inserted=True,
            faults=tuple(sorted(set(faults))),
            trace=trace,
            waypoint_count=8,
            max_ik_residual_m=max_residual,
        )
    except _BudgetExceeded:
        observation = backend.observe()
        return fail("step_budget_exhausted", observation, None)


def _occluded(sample: SampledPerturbation) -> bool:
    # A deterministic, seed-derived draw: no wall clock, no global RNG.
    digest = hashlib.sha256(f"occlusion:{sample.seed}:{sample.object_dx_m:.9f}".encode()).digest()
    return (digest[0] / 255.0) < sample.occlusion_probability


class _BudgetExceeded(RuntimeError):
    pass


def task_config_hash(scene: CellScene, sample: SampledPerturbation, backend: str, dt_s: float) -> str:
    payload = {
        "scene": scene.scene_hash,
        "perturbation": sample.record(),
        "backend": backend,
        "dt_s": dt_s,
        "task": "ocu_cell_pick_insert_v1",
    }
    blob = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return "sha256:" + hashlib.sha256(blob).hexdigest()
