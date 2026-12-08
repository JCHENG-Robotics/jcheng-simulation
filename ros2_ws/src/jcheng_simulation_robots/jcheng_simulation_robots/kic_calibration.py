"""KIC G1.1/G2R: offline kinematic calibration solver.

The solver estimates candidate joint zero offsets, a base translation and a
tool translation from independent SE(3) observations.  It never writes to a
robot description, device profile or controller.  All outputs are candidate
calibrations with an explicit covariance/conditioning report.

Model:

    q_model = S * q_raw + b
    T_world_tcp = T_base_delta * FK(q_model) * T_flange_tcp

``S`` is a discrete sign mask searched separately; ``b`` and the translations
are continuous parameters.  A full 6-DOF base/tool transform is deliberately
not enabled by default because it is usually unobservable from a small pose
set; the caller can add modes explicitly.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np
from scipy.optimize import least_squares

from .kic_kinematics import KicChain

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
PARAMETER_NAMES = (
    "zero_joint1",
    "zero_joint2",
    "zero_joint3",
    "zero_joint4",
    "zero_joint5",
    "zero_joint6",
    "base_x",
    "base_y",
    "base_z",
    "tcp_x",
    "tcp_y",
    "tcp_z",
)


def so3_log(rotation: np.ndarray) -> np.ndarray:
    """Axis-angle vector of a rotation matrix."""

    value = (float(np.trace(rotation)) - 1.0) / 2.0
    angle = math.acos(max(-1.0, min(1.0, value)))
    axis = np.array(
        [
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
        ]
    )
    if angle < 1e-9:
        # The trace rounds to exactly 3 for rotations below the double
        # precision of acos, but the antisymmetric part still carries the
        # angle. log(R) ~= vee((R - R^T)/2) for small angles; returning zero
        # here would erase finite-difference orientation derivatives.
        return 0.5 * axis
    norm = float(np.linalg.norm(axis))
    if norm < 1e-9:
        # Near an exact half-turn the antisymmetric part vanishes but the
        # rotation is not identity. Recover the axis from the symmetric part:
        # R = 2 a a^T - I at pi, so (R + R^T)/2 + I = 2 a a^T.
        symmetric = (rotation + rotation.T) / 2.0
        outer = (symmetric + np.eye(3)) / 2.0
        index = int(np.argmax(np.diag(outer)))
        candidate = outer[:, index] / math.sqrt(max(outer[index, index], 1e-15))
        length = float(np.linalg.norm(candidate))
        if length < 1e-9:
            return np.zeros(3)
        return candidate / length * angle
    return axis / norm * angle


def so3_exp(vector: np.ndarray) -> np.ndarray:
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.eye(3)
    axis = np.asarray(vector, dtype=np.float64) / angle
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    return np.array(
        [
            [x * x * one_c + c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, y * y * one_c + c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, z * z * one_c + c],
        ]
    )


@dataclass(frozen=True)
class CalibrationObservation:
    q_raw: tuple[float, ...]
    position_m: tuple[float, float, float]
    rotation: tuple[tuple[float, float, float], ...] | None = None


@dataclass(frozen=True)
class CalibrationResult:
    parameters: np.ndarray
    parameter_names: tuple[str, ...]
    covariance: np.ndarray | None
    singular_values: np.ndarray
    rank: int
    condition_number: float | None
    cost: float
    optimality: float
    status: int
    message: str
    robust_loss: str
    residual_count: int

    def as_dict(self) -> dict[str, object]:
        return {
            "parameters": {name: float(value) for name, value in zip(self.parameter_names, self.parameters)},
            "parameter_names": list(self.parameter_names),
            "covariance": self.covariance.tolist() if self.covariance is not None else None,
            "singular_values": self.singular_values.tolist(),
            "rank": self.rank,
            "condition_number": self.condition_number,
            "cost": self.cost,
            "optimality": self.optimality,
            "status": self.status,
            "message": self.message,
            "robust_loss": self.robust_loss,
            "residual_count": self.residual_count,
        }


def _tcp_pose(
    chain: KicChain,
    q_raw: Sequence[float],
    zero_offsets: np.ndarray,
    base_xyz: np.ndarray,
    tcp_xyz: np.ndarray,
    signs: Sequence[int],
) -> np.ndarray:
    values = {}
    for index, name in enumerate(JOINTS):
        values[name] = float(signs[index]) * float(q_raw[index]) + float(zero_offsets[index])
    values["gripper"] = float(q_raw[6])
    pose = chain.forward(values)["link6"].copy()
    pose[:3, 3] += pose[:3, :3] @ tcp_xyz + base_xyz
    return pose


def _split_parameters(parameters: np.ndarray, estimate_base: bool) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if estimate_base:
        return parameters[:6], parameters[6:9], parameters[9:12]
    return parameters[:6], np.zeros(3), parameters[6:9]


def calibration_residuals(
    parameters: np.ndarray,
    observations: Sequence[CalibrationObservation],
    chain: KicChain,
    signs: Sequence[int] = (1, 1, 1, 1, 1, 1),
    use_orientation: bool = True,
    estimate_base: bool = False,
) -> np.ndarray:
    zero, base, tcp = _split_parameters(np.asarray(parameters, dtype=np.float64), estimate_base)
    residuals: list[float] = []
    for observation in observations:
        predicted = _tcp_pose(chain, observation.q_raw, zero, base, tcp, signs)
        residuals.extend(float(value) for value in predicted[:3, 3] - np.asarray(observation.position_m))
        if use_orientation:
            if observation.rotation is None:
                raise ValueError("orientation residual requested without a rotation")
            observed = np.asarray(observation.rotation, dtype=np.float64)
            residuals.extend(float(value) for value in so3_log(predicted[:3, :3].T @ observed))
    return np.asarray(residuals, dtype=np.float64)


def fit_calibration(
    observations: Sequence[CalibrationObservation],
    chain: KicChain,
    *,
    signs: Sequence[int] = (1, 1, 1, 1, 1, 1),
    initial: np.ndarray | None = None,
    lower: np.ndarray | None = None,
    upper: np.ndarray | None = None,
    use_orientation: bool = True,
    estimate_base: bool = False,
    robust_loss: str = "huber",
    f_scale: float = 1e-4,
    sigma_m: float = 1e-4,
    max_nfev: int = 5000,
) -> CalibrationResult:
    if len(observations) < 3:
        raise ValueError("at least three observations are required")
    count = 12 if estimate_base else 9
    start = np.zeros(count) if initial is None else np.asarray(initial, dtype=np.float64)
    if start.shape != (count,):
        raise ValueError(f"initial must have {count} entries")
    if lower is None:
        lower = np.full(count, -np.inf)
    if upper is None:
        upper = np.full(count, np.inf)
    solution = least_squares(
        calibration_residuals,
        start,
        args=(observations, chain, signs, use_orientation, estimate_base),
        bounds=(lower, upper),
        loss=robust_loss,
        f_scale=f_scale,
        x_scale="jac",
        max_nfev=max_nfev,
    )
    jacobian = solution.jac
    # Normalise parameter columns so mixed rad/metre units do not dominate the
    # reported condition number.  The covariance is mapped back afterwards.
    column_norm = np.linalg.norm(jacobian, axis=0)
    column_norm = np.maximum(column_norm, 1e-15)
    normalized = jacobian / column_norm
    singular = np.linalg.svd(normalized, compute_uv=False)
    rank = int(np.sum(singular > max(singular[0], 1.0) * 5e-4)) if singular.size else 0
    condition = float(singular[0] / singular[-1]) if singular.size and singular[-1] > 0 else None
    covariance = None
    dof = max(1, jacobian.shape[0] - jacobian.shape[1])
    residual_norm = float(np.sum(solution.fun**2))
    if jacobian.shape[0] > jacobian.shape[1] and rank == count:
        # Gate on the reported identifiable rank: a machine-precision inverse
        # of an unobservable direction would fabricate a finite covariance.
        normal = normalized.T @ normalized
        normalized_cov = np.linalg.inv(normal) * (residual_norm / dof)
        covariance = normalized_cov / np.outer(column_norm, column_norm)
    names = PARAMETER_NAMES if estimate_base else PARAMETER_NAMES[:6] + PARAMETER_NAMES[9:]
    return CalibrationResult(
        parameters=solution.x,
        parameter_names=names,
        covariance=covariance,
        singular_values=singular,
        rank=rank,
        condition_number=condition,
        cost=float(solution.cost),
        optimality=float(solution.optimality),
        status=int(solution.status),
        message=str(solution.message),
        robust_loss=robust_loss,
        residual_count=int(jacobian.shape[0]),
    )


def sign_search(
    observations: Sequence[CalibrationObservation],
    chain: KicChain,
    *,
    use_orientation: bool = True,
    estimate_base: bool = False,
    robust_loss: str = "huber",
    f_scale: float = 1e-4,
    masks: Sequence[int] | None = None,
) -> list[dict[str, object]]:
    """Fit every discrete sign mask and return ranked candidates."""

    results = []
    for mask in (range(64) if masks is None else masks):
        signs = tuple(-1 if (mask >> index) & 1 else 1 for index in range(6))
        try:
            result = fit_calibration(
                observations,
                chain,
                signs=signs,
                use_orientation=use_orientation,
                estimate_base=estimate_base,
                robust_loss=robust_loss,
                f_scale=f_scale,
                max_nfev=300,
            )
            results.append(
                {
                    "mask": mask,
                    "signs": list(signs),
                    "cost": result.cost,
                    "rank": result.rank,
                    "condition_number": result.condition_number,
                    "parameters": result.as_dict()["parameters"],
                }
            )
        except Exception as exc:  # retain the failure, do not drop the candidate
            results.append({"mask": mask, "signs": list(signs), "error": str(exc)})
    results.sort(key=lambda item: item.get("cost", math.inf))
    return results


def synthetic_observations(
    chain: KicChain,
    *,
    seed: int = 20261208,
    count: int = 24,
    zero_offsets: Sequence[float] = (0.01, -0.02, 0.015, -0.01, 0.008, -0.012),
    base_xyz: Sequence[float] = (0.0, 0.0, 0.0),
    tcp_xyz: Sequence[float] = (0.0, 0.0, 0.15),
    noise_m: float = 2e-4,
    noise_rad: float = 2e-4,
    outlier_count: int = 0,
    joint_span: float = 0.35,
) -> tuple[list[CalibrationObservation], np.ndarray]:
    """Generate a deterministic synthetic observation set and its truth vector."""

    rng = np.random.default_rng(seed)
    truth = np.asarray(list(zero_offsets) + list(base_xyz) + list(tcp_xyz), dtype=np.float64)
    observations = []
    for index in range(count):
        q = []
        for name in JOINTS:
            joint = chain.joints[name]
            assert joint.lower is not None and joint.upper is not None
            midpoint = (joint.lower + joint.upper) / 2.0
            span = min(joint_span, (joint.upper - joint.lower) / 2.0)
            q.append(float(rng.uniform(midpoint - span, midpoint + span)))
        q.append(float(rng.uniform(0.0, 0.1)))
        pose = _tcp_pose(chain, q, truth[:6], truth[6:9], truth[9:12], (1, 1, 1, 1, 1, 1))
        position = pose[:3, 3] + rng.normal(0.0, noise_m, 3)
        rotation = pose[:3, :3] @ so3_exp(rng.normal(0.0, noise_rad, 3))
        if index < outlier_count:
            position = position + rng.normal(0.0, 0.02, 3)
        observations.append(
            CalibrationObservation(
                q_raw=tuple(q),
                position_m=tuple(float(value) for value in position),
                rotation=tuple(tuple(float(value) for value in row) for row in rotation),
            )
        )
    return observations, truth


def parameter_correlation(result: CalibrationResult) -> np.ndarray | None:
    if result.covariance is None:
        return None
    std = np.sqrt(np.maximum(np.diag(result.covariance), 1e-30))
    return result.covariance / np.outer(std, std)
