"""KIC G1.1/G2R: synthetic observability and observation-protocol design.

The design uses the same 9 parameters as the calibration engine (six joint
zero offsets and a tool-frame translation).  It computes an information matrix
for candidate pose sets; it does not send any pose to a robot.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from .kic_kinematics import KicChain
from .kic_uncertainty import pose_jacobian

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


@dataclass(frozen=True)
class ObservationProtocol:
    protocol_id: str
    poses: int
    joint_span_rad: float
    position_sigma_m: float
    orientation_sigma_rad: float
    use_position: bool = True
    use_orientation: bool = True
    #: Nominal tool translation used by the calibration model; the information
    #: matrix must differentiate the same TCP, including its rotational lever.
    tcp_offset_m: float = 0.15


STANDARD_PROTOCOL = ObservationProtocol("standard", 20, 0.30, 5e-4, 2e-3)


def _candidate_poses(chain: KicChain, poses: int, span: float, seed: int) -> list[np.ndarray]:
    rng = np.random.default_rng(seed)
    result = []
    for _ in range(poses):
        q = []
        for name in JOINTS:
            joint = chain.joints[name]
            assert joint.lower is not None and joint.upper is not None
            midpoint = (joint.lower + joint.upper) / 2.0
            width = min(span, (joint.upper - joint.lower) / 2.0)
            q.append(float(rng.uniform(midpoint - width, midpoint + width)))
        q.append(0.05)
        result.append(np.asarray(q))
    return result


def _tcp_position(chain: KicChain, q: Sequence[float], tcp_offset_m: float) -> np.ndarray:
    pose = chain.forward({name: float(q[index]) for index, name in enumerate(JOINTS)})["link6"]
    return pose[:3, 3] + pose[:3, :3] @ np.array([0.0, 0.0, tcp_offset_m])


def _tcp_jacobian(chain: KicChain, q: Sequence[float], tcp_offset_m: float) -> np.ndarray:
    """6x6 Jacobian of the TCP pose (linear rows in m/rad, angular in rad/rad)."""

    jac = pose_jacobian(chain, q)
    eps = 1e-6
    for index, name in enumerate(JOINTS):
        plus = [float(value) for value in q]
        minus = [float(value) for value in q]
        plus[index] += eps
        minus[index] -= eps
        jac[:3, index] = (
            _tcp_position(chain, plus, tcp_offset_m)
            - _tcp_position(chain, minus, tcp_offset_m)
        ) / (2 * eps)
    return jac


def information_matrix(
    chain: KicChain,
    poses: Sequence[np.ndarray],
    *,
    position_sigma_m: float = 5e-4,
    orientation_sigma_rad: float = 2e-3,
    use_position: bool = True,
    use_orientation: bool = True,
    tcp_offset_m: float = 0.15,
) -> np.ndarray:
    """Weighted information matrix for six zero offsets and three TCP offsets.

    The joint columns differentiate the nominal TCP position (link6 origin plus
    the rotated tool translation), matching the calibration model, so the tool's
    rotational lever arm is not omitted.
    """

    rows: list[np.ndarray] = []
    for q in poses:
        jac = _tcp_jacobian(chain, q, tcp_offset_m)
        pose = chain.forward({name: float(q[index]) for index, name in enumerate(JOINTS)})["link6"]
        tcp = np.zeros((3, 3))
        # Tool-frame translation columns: d position / d tcp = R_link6.
        tcp[:3, :3] = pose[:3, :3]
        block = np.hstack([jac, np.vstack([tcp, np.zeros((3, 3))])])
        if use_position and use_orientation:
            rows.append(block)
        elif use_position:
            rows.append(block[:3, :])
        elif use_orientation:
            rows.append(block[3:, :])
        else:
            raise ValueError("at least one observation channel is required")
    design = np.vstack(rows)
    weights = []
    if use_position:
        weights.extend([1.0 / position_sigma_m] * 3)
    if use_orientation:
        weights.extend([1.0 / orientation_sigma_rad] * 3)
    # The row order in each block is position then orientation; scaling each
    # 6-row block by the same weights is equivalent to weighting each channel.
    block_count = len(rows)
    row_weights = np.tile(np.asarray(weights), block_count)
    weighted = design * row_weights[:, None]
    return weighted.T @ weighted


def summarize_information(information: np.ndarray) -> dict[str, object]:
    """Report normalized rank and uncertainty for the nine-parameter model."""
    column_norm = np.sqrt(np.diag(information))
    column_norm = np.maximum(column_norm, 1e-15)
    normalized = information / np.outer(column_norm, column_norm)
    singular = np.linalg.svd(normalized, compute_uv=False)
    rank = int(np.sum(singular > max(singular[0], 1.0) * 1e-6))
    condition = float(singular[0] / singular[-1]) if singular[-1] > 0 else None
    logdet = float(np.sum(np.log(np.maximum(singular, 1e-30))))
    covariance = None
    if rank == information.shape[0] and np.linalg.matrix_rank(information) == information.shape[0]:
        covariance = np.linalg.inv(information)
    return {
        "rank": rank,
        "condition_number": condition,
        "logdet_normalized_information": logdet,
        "parameter_sigma": {
            name: float(math.sqrt(max(covariance[index, index], 0.0)))
            if covariance is not None
            else None
            for index, name in enumerate(
                ("zero_joint1", "zero_joint2", "zero_joint3", "zero_joint4", "zero_joint5", "zero_joint6", "tcp_x", "tcp_y", "tcp_z")
            )
        },
        # Joint-offset sigmas are radians and TCP sigmas are metres; one
        # maximum across both is not a dimensionally meaningful bound.
        "max_joint_sigma_rad": (
            float(np.sqrt(np.max(np.diag(covariance)[:6]))) if covariance is not None else None
        ),
        "max_tcp_sigma_m": (
            float(np.sqrt(np.max(np.diag(covariance)[6:]))) if covariance is not None else None
        ),
    }


def assess_protocol(chain: KicChain, protocol: ObservationProtocol, seed: int) -> dict[str, object]:
    poses = _candidate_poses(chain, protocol.poses, protocol.joint_span_rad, seed)
    information = information_matrix(
        chain,
        poses,
        position_sigma_m=protocol.position_sigma_m,
        orientation_sigma_rad=protocol.orientation_sigma_rad,
        use_position=protocol.use_position,
        use_orientation=protocol.use_orientation,
        tcp_offset_m=protocol.tcp_offset_m,
    )
    return {
        "protocol_id": protocol.protocol_id,
        "poses": protocol.poses,
        "joint_span_rad": protocol.joint_span_rad,
        "position_sigma_m": protocol.position_sigma_m,
        "orientation_sigma_rad": protocol.orientation_sigma_rad,
        "use_position": protocol.use_position,
        "use_orientation": protocol.use_orientation,
        **summarize_information(information),
        "interpretation": (
            "Synthetic information only. Rank<9 or condition>1e6 means the protocol "
            "does not identify all nine parameters; a low residual is not calibration."
        ),
    }
