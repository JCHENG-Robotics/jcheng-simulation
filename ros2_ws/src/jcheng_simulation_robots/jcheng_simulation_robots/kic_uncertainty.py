"""KIC G1.1/G2R: sensitivity, coupling and bounded uncertainty utilities."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

from .kic_kinematics import KicChain, orientation_error

JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def pose_jacobian(chain: KicChain, q: Sequence[float]) -> np.ndarray:
    """6x6 geometric Jacobian of link6 in the base frame.

    Linear rows are metres per radian; angular rows are radians per radian.
    Finite differences are used so the result is independent of the analytic
    FK implementation's internals.
    """

    base = {name: float(q[index]) for index, name in enumerate(JOINTS)}
    base["gripper"] = float(q[6]) if len(q) > 6 else 0.0
    jac = np.zeros((6, 6))
    eps = 1e-6
    for index, name in enumerate(JOINTS):
        plus = dict(base)
        minus = dict(base)
        plus[name] += eps
        minus[name] -= eps
        t_plus = chain.forward(plus)["link6"]
        t_minus = chain.forward(minus)["link6"]
        jac[:3, index] = (t_plus[:3, 3] - t_minus[:3, 3]) / (2 * eps)
        relative = t_plus[:3, :3] @ t_minus[:3, :3].T
        angle = math.acos(max(-1.0, min(1.0, (float(np.trace(relative)) - 1.0) / 2.0)))
        if angle < 1e-12:
            omega = np.zeros(3)
        else:
            axis = np.array(
                [
                    relative[2, 1] - relative[1, 2],
                    relative[0, 2] - relative[2, 0],
                    relative[1, 0] - relative[0, 1],
                ]
            )
            norm = float(np.linalg.norm(axis))
            omega = axis / norm * angle / (2 * eps) if norm > 0 else np.zeros(3)
        jac[3:, index] = omega
    return jac


def base_tcp_coupling_rank(chain: KicChain, poses, tcp_offset: float = 0.15) -> dict[str, object]:
    """Rank of the stacked joint/base/TCP position sensitivity matrix.

    ``poses`` is one configuration (array) or a sequence of configurations.  The
    columns are six joint offsets, three base translations and three TCP
    translations.  At a *fixed* orientation the translation blocks are
    ``[R, I]`` and only three combinations are observable; stacking poses with
    different orientations raises that toward six, so the gauge conclusion is
    restricted to fixed-orientation observations.
    """

    if isinstance(poses, np.ndarray) and poses.ndim == 1:
        poses = [poses]
    blocks = []
    for q in poses:
        jac = pose_jacobian(chain, q)
        base = np.eye(3)
        tcp = chain.forward({name: float(q[index]) for index, name in enumerate(JOINTS)})["link6"][:3, :3]
        blocks.append(np.hstack([jac[:3, :], base, tcp]))
    combined = np.vstack(blocks)
    singular = np.linalg.svd(combined, compute_uv=False)
    rank = int(np.sum(singular > max(singular[0], 1.0) * 1e-8))
    return {
        "poses": int(len(blocks)),
        "position_jacobian_shape": list(combined.shape),
        "rank": rank,
        "singular_values": singular.tolist(),
        "interpretation": (
            "Fixed-orientation position-only observations gauge-couple base and TCP "
            "translation (rank 3); orientation diversity can raise the stacked rank "
            "toward 6."
        ),
    }


def monte_carlo_tcp(
    chain: KicChain,
    states: np.ndarray,
    *,
    sigma_rad: float,
    samples: int = 2000,
    seed: int = 20261208,
    tcp_offset: float = 0.15,
) -> dict[str, object]:
    """Bounded Monte Carlo displacement from declared zero-offset uncertainty.

    ``sigma_rad`` is a declared sensitivity scale, not a calibrated covariance.
    """

    rng = np.random.default_rng(seed)
    states = np.asarray(states, dtype=np.float64)
    selected = states[:: max(1, len(states) // 40)]
    translations = []
    rotations = []
    for state in selected:
        q = state[:7].copy()
        baseline = chain.forward({name: float(q[index]) for index, name in enumerate(JOINTS)})["link6"]
        base_tcp = baseline[:3, 3] + baseline[:3, :3] @ np.array([0.0, 0.0, tcp_offset])
        for _ in range(samples):
            perturbed = q.copy()
            perturbed[:6] += rng.normal(0.0, sigma_rad, 6)
            pose = chain.forward({name: float(perturbed[index]) for index, name in enumerate(JOINTS)})["link6"]
            tcp = pose[:3, 3] + pose[:3, :3] @ np.array([0.0, 0.0, tcp_offset])
            translations.append(float(np.linalg.norm(tcp - base_tcp)))
            # An SO(3) angle, not the Frobenius matrix distance (which is
            # 2*sqrt(2)*sin(theta/2) and inflates small rotations by ~sqrt(2)).
            rotations.append(orientation_error(baseline[:3, :3], pose[:3, :3]))
    translation = np.asarray(translations)
    rotation = np.asarray(rotations)
    return {
        "sigma_rad": sigma_rad,
        "samples_per_state": samples,
        "states": int(len(selected)),
        "translation_p50_m": float(np.percentile(translation, 50)),
        "translation_p95_m": float(np.percentile(translation, 95)),
        "translation_max_m": float(translation.max()),
        "rotation_p95_rad": float(np.percentile(rotation, 95)),
        "interpretation": "Declared sensitivity range, not a calibrated probability model.",
    }


def tcp_candidate_differences(chain: KicChain, states: np.ndarray) -> dict[str, object]:
    candidates = (0.1425, 0.1500, 0.1065)
    states = np.asarray(states, dtype=np.float64)
    selected = states[:: max(1, len(states) // 200)]
    distances = []
    for state in selected:
        q = {name: float(state[index]) for index, name in enumerate(JOINTS)}
        pose = chain.forward(q)["link6"]
        points = [pose[:3, 3] + pose[:3, :3] @ np.array([0.0, 0.0, offset]) for offset in candidates]
        distances.append(
            [
                float(np.linalg.norm(points[0] - points[1])),
                float(np.linalg.norm(points[0] - points[2])),
                float(np.linalg.norm(points[1] - points[2])),
            ]
        )
    distances = np.asarray(distances)
    return {
        "candidates_m": list(candidates),
        "pairwise_m": {
            "0.1425_vs_0.1500": {"median": float(np.median(distances[:, 0])), "max": float(distances[:, 0].max())},
            "0.1425_vs_0.1065": {"median": float(np.median(distances[:, 1])), "max": float(distances[:, 1].max())},
            "0.1500_vs_0.1065": {"median": float(np.median(distances[:, 2])), "max": float(distances[:, 2].max())},
        },
        "orientation_difference": 0.0,
        "interpretation": (
            "Orientation-only observations cannot distinguish these TCP candidates; "
            "position-only observations can only if the measurement uncertainty is "
            "smaller than the pairwise separation."
        ),
    }
