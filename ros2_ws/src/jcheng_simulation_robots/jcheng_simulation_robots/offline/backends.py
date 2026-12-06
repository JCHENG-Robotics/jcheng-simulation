"""Offline execution backends: mock, kinematic, replay and a refused hardware stub.

The ladder is explicit about what each backend can prove:

- ``mock``      L0: deterministic sequencing against a first-order joint model.
- ``kinematic`` L1: exact joint targets and FK geometry, no dynamics or contact.
- ``replay``    L3: recorded joint samples replayed without a robot, no physics.
- ``hardware``  L4: reserved and refused; this repository never opens a device.

A passing run on one rung is not evidence for a higher rung. The information is
carried in :class:`BackendInfo` and copied into every execution record.
"""

from __future__ import annotations

import math
import random
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from typing import Mapping, Sequence

from ..plant import JointLimit, JointPlant
from ..profile import Profile
from .kinematics import Chain, forward_kinematics
from .types import BackendInfo, Observation


class BackendError(RuntimeError):
    """A backend could not honour a request."""


class HardwareAccessDenied(PermissionError):
    """Raised for every attempt to construct the hardware backend."""


class OfflineBackend(ABC):
    """Common interface. ``step`` advances simulated time, never wall time."""

    @property
    @abstractmethod
    def info(self) -> BackendInfo:
        raise NotImplementedError

    @property
    @abstractmethod
    def joint_names(self) -> tuple[str, ...]:
        raise NotImplementedError

    @property
    @abstractmethod
    def t_s(self) -> float:
        raise NotImplementedError

    @abstractmethod
    def reset(self) -> None:
        raise NotImplementedError

    @abstractmethod
    def step(self, targets: Mapping[str, float], dt_s: float) -> Observation:
        raise NotImplementedError

    @abstractmethod
    def observe(self) -> Observation:
        raise NotImplementedError

    def close(self) -> None:
        """Release resources. Offline backends hold none, so this is a no-op."""


def _limits(profile: Profile) -> dict[str, JointLimit]:
    return {joint.name: JointLimit(joint.lower, joint.upper, joint.velocity) for joint in profile.joints}


def _clamp(profile: Profile, targets: Mapping[str, float]) -> dict[str, float]:
    limits = _limits(profile)
    unknown = set(targets) - set(limits)
    if unknown:
        raise BackendError(f"targets for unknown joints: {sorted(unknown)}")
    missing = set(limits) - set(targets)
    if missing:
        raise BackendError(f"targets missing joints: {sorted(missing)}")
    return {name: limits[name].clamp(targets[name]) for name in limits}


@dataclass
class MockBackend(OfflineBackend):
    """L0: the profile-driven first-order plant behind the mock ROS node."""

    profile: Profile
    chain: Chain
    seed: int = 0
    occlusion_probability: float = 0.0
    observation_noise_rad: float = 0.0
    command_latency_steps: int = 0

    def __post_init__(self) -> None:
        self._plant = JointPlant(
            _limits(self.profile),
            self.profile.joint_names,
            time_constant_s=self.profile.mock.time_constant_s,
            initial=self.profile.mock.initial,
        )
        self._names = tuple(self.profile.joint_names)
        self._time_s = 0.0
        self._rng = random.Random(self.seed)
        self._queue: deque[dict[str, float]] = deque()

    @property
    def info(self) -> BackendInfo:
        return BackendInfo(
            name="mock",
            level="L0",
            physics=False,
            deterministic=True,
            hardware_access="none",
            description="first-order joint plant; no contact, sensor or servo model",
        )

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._names

    @property
    def t_s(self) -> float:
        return self._time_s

    def reset(self) -> None:
        self.__post_init__()

    def step(self, targets: Mapping[str, float], dt_s: float) -> Observation:
        if not dt_s > 0.0:
            raise BackendError("dt_s must be > 0")
        command = _clamp(self.profile, targets)
        if self.command_latency_steps:
            self._queue.append(command)
            if len(self._queue) <= self.command_latency_steps:
                command = dict(self._plant.targets)
            else:
                command = self._queue.popleft()
        self._plant.set_targets(command)
        self._plant.step(dt_s)
        self._time_s += dt_s
        return self.observe()

    def observe(self) -> Observation:
        positions = dict(self._plant.positions)
        noisy = {
            name: positions[name] + self._rng.uniform(-self.observation_noise_rad, self.observation_noise_rad)
            for name in self._names
        }
        faults: list[str] = []
        if self.occlusion_probability and self._rng.random() < self.occlusion_probability:
            faults.append("target_occluded")
        tcp = forward_kinematics(self.chain, positions)
        return Observation(
            t_s=self._time_s,
            positions=noisy,
            velocities=dict(self._plant.velocities),
            tcp_pose=tcp,
            truth_source="simulated",
            valid=True,
            faults=tuple(faults),
        )


@dataclass
class KinematicBackend(OfflineBackend):
    """L1: exact joint targets plus URDF FK. No dynamics, contact or tracking error."""

    profile: Profile
    chain: Chain
    seed: int = 0

    def __post_init__(self) -> None:
        self._names = tuple(self.profile.joint_names)
        self._limits = _limits(self.profile)
        self._positions = {
            name: self._limits[name].clamp(self.profile.mock.initial.get(name, 0.0)) for name in self._names
        }
        self._time_s = 0.0

    @property
    def info(self) -> BackendInfo:
        return BackendInfo(
            name="kinematic",
            level="L1",
            physics=False,
            deterministic=True,
            hardware_access="none",
            description="exact joint targets and URDF FK; no dynamics, contact or tracking error",
        )

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._names

    @property
    def t_s(self) -> float:
        return self._time_s

    def reset(self) -> None:
        self.__post_init__()

    def step(self, targets: Mapping[str, float], dt_s: float) -> Observation:
        if not dt_s > 0.0:
            raise BackendError("dt_s must be > 0")
        command = _clamp(self.profile, targets)
        self._velocities = {
            name: (command[name] - self._positions[name]) / dt_s for name in self._names
        }
        self._positions = command
        self._time_s += dt_s
        return self.observe()

    def observe(self) -> Observation:
        return Observation(
            t_s=self._time_s,
            positions=dict(self._positions),
            velocities=dict(getattr(self, "_velocities", {name: 0.0 for name in self._names})),
            tcp_pose=forward_kinematics(self.chain, self._positions),
            truth_source="simulated",
            valid=True,
        )


@dataclass
class ReplayBackend(OfflineBackend):
    """L3: replay recorded joint samples. The source class is caller-declared."""

    samples: Sequence[Mapping[str, object]]
    joint_names_: Sequence[str]
    seed: int = 0
    source_class: str = "recorded"
    gap_steps: Sequence[int] = ()

    def __post_init__(self) -> None:
        if not self.samples:
            raise BackendError("replay needs at least one sample")
        self._names = tuple(self.joint_names_)
        if not self._names:
            raise BackendError("replay needs joint names")
        if self.source_class not in {"recorded", "synthetic", "simulation"}:
            raise BackendError("source_class must be recorded, synthetic or simulation")
        self._cursor = 0
        self._gaps = set(int(item) for item in self.gap_steps)
        self._chain: Chain | None = None

    def attach_chain(self, chain: Chain) -> None:
        """Optional FK for replay observations; without it the TCP pose is zeros."""

        self._chain = chain

    @property
    def info(self) -> BackendInfo:
        return BackendInfo(
            name="replay",
            level="L3",
            physics=False,
            deterministic=True,
            hardware_access="none",
            description=f"{self.source_class} joint-sample replay; no physics or closed loop",
        )

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._names

    @property
    def t_s(self) -> float:
        return self._time()

    def reset(self) -> None:
        self._cursor = 0

    def _time(self) -> float:
        sample = self.samples[min(self._cursor, len(self.samples) - 1)]
        return float(sample.get("t_s", 0.0))

    def _positions(self) -> dict[str, float]:
        sample = self.samples[min(self._cursor, len(self.samples) - 1)]
        raw = sample.get("positions")
        if not isinstance(raw, Mapping):
            raise BackendError("replay sample has no positions mapping")
        missing = set(self._names) - set(raw)
        if missing:
            raise BackendError(f"replay sample missing joints: {sorted(missing)}")
        positions = {name: float(raw[name]) for name in self._names}
        if not all(math.isfinite(value) for value in positions.values()):
            raise BackendError("replay sample has a non-finite position")
        return positions

    def step(self, targets: Mapping[str, float], dt_s: float) -> Observation:
        if not dt_s > 0.0:
            raise BackendError("dt_s must be > 0")
        if self._cursor < len(self.samples) - 1:
            self._cursor += 1
        return self.observe()

    def observe(self) -> Observation:
        positions = self._positions()
        tcp = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        if self._chain is not None:
            tcp = forward_kinematics(self._chain, positions)
        valid = self._cursor not in self._gaps
        return Observation(
            t_s=self._time(),
            positions=positions,
            velocities={},
            tcp_pose=tcp,
            truth_source=self.source_class,
            valid=valid,
            faults=() if valid else ("replay_gap",),
        )


class ReservedHardwareBackend(OfflineBackend):
    """L4 placeholder. Constructing it always fails closed."""

    def __init__(self, *_: object, **__: object) -> None:
        raise HardwareAccessDenied(
            "hardware backend is reserved for a separately authorized on-robot session; "
            "the offline ladder refuses to open a device"
        )

    @property
    def info(self) -> BackendInfo:
        raise HardwareAccessDenied("hardware backend is not available offline")

    @property
    def joint_names(self) -> tuple[str, ...]:
        raise HardwareAccessDenied("hardware backend is not available offline")

    @property
    def t_s(self) -> float:
        raise HardwareAccessDenied("hardware backend is not available offline")

    def reset(self) -> None:
        raise HardwareAccessDenied("hardware backend is not available offline")

    def step(self, targets: Mapping[str, float], dt_s: float) -> Observation:
        raise HardwareAccessDenied("hardware backend is not available offline")

    def observe(self) -> Observation:
        raise HardwareAccessDenied("hardware backend is not available offline")


BACKENDS = ("mock", "kinematic", "replay")


def build_backend(
    kind: str,
    profile: Profile,
    chain: Chain,
    *,
    seed: int = 0,
    replay_samples: Sequence[Mapping[str, object]] | None = None,
    replay_joint_names: Sequence[str] | None = None,
    replay_source_class: str = "recorded",
    replay_gap_steps: Sequence[int] = (),
    occlusion_probability: float = 0.0,
    observation_noise_rad: float = 0.0,
    command_latency_steps: int = 0,
) -> OfflineBackend:
    """Build one of the three offline backends. ``hardware`` is always refused."""

    if kind == "mock":
        return MockBackend(
            profile,
            chain,
            seed=seed,
            occlusion_probability=occlusion_probability,
            observation_noise_rad=observation_noise_rad,
            command_latency_steps=command_latency_steps,
        )
    if kind == "kinematic":
        return KinematicBackend(profile, chain, seed=seed)
    if kind == "replay":
        if replay_samples is None or replay_joint_names is None:
            raise BackendError("replay backend needs samples and joint names")
        backend = ReplayBackend(
            replay_samples,
            replay_joint_names,
            seed=seed,
            source_class=replay_source_class,
            gap_steps=replay_gap_steps,
        )
        backend.attach_chain(chain)
        return backend
    if kind == "hardware":
        raise HardwareAccessDenied(
            "hardware backend is reserved for a separately authorized on-robot session; "
            "the offline ladder refuses to open a device"
        )
    raise BackendError(f"unknown backend {kind!r}; choose one of {', '.join(BACKENDS)}")
