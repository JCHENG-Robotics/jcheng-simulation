"""Shared value types for the offline execution ladder."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping

Pose = tuple[float, float, float, float, float, float]


@dataclass(frozen=True)
class JointSample:
    """One joint-space sample. Units are radians (and metres for a prismatic joint)."""

    t_s: float
    positions: Mapping[str, float]
    velocities: Mapping[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class Observation:
    """What a backend reports. ``valid`` is false for stale or occluded samples."""

    t_s: float
    positions: Mapping[str, float]
    velocities: Mapping[str, float]
    tcp_pose: Pose
    truth_source: str
    valid: bool = True
    faults: tuple[str, ...] = ()


@dataclass(frozen=True)
class BackendInfo:
    """Declared capability of a backend, used in every execution record."""

    name: str
    level: str
    physics: bool
    deterministic: bool
    hardware_access: str
    description: str
