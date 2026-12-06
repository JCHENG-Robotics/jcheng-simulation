"""Seeded perturbation ranges for the offline cell task.

The ranges are engineering assumptions, not measured error distributions. They
are deliberately explicit so a report never has to guess what "randomized"
meant. Every draw is recorded with the seed and the derived configuration hash.
"""

from __future__ import annotations

import hashlib
import json
import random
from dataclasses import asdict, dataclass
from typing import Any

from .scene import CellScene


class PerturbationError(ValueError):
    """A perturbation range is invalid."""


@dataclass(frozen=True)
class PerturbationConfig:
    object_xy_m: float = 0.010
    object_yaw_rad: float = 0.15
    camera_translation_m: float = 0.005
    camera_rotation_rad: float = 0.01
    depth_scale_error: float = 0.02
    grasp_offset_m: float = 0.004
    slot_clearance_delta_m: float = 0.002
    friction_scale: float = 0.15
    object_mass_scale: float = 0.10
    occlusion_probability: float = 0.05
    command_latency_steps: int = 2
    observation_noise_rad: float = 0.001
    seed: int = 0

    def validate(self) -> None:
        non_negative = (
            "object_xy_m",
            "object_yaw_rad",
            "camera_translation_m",
            "camera_rotation_rad",
            "depth_scale_error",
            "grasp_offset_m",
            "slot_clearance_delta_m",
            "friction_scale",
            "object_mass_scale",
            "observation_noise_rad",
        )
        for name in non_negative:
            value = getattr(self, name)
            if not (0.0 <= float(value) < 1.0):
                raise PerturbationError(f"{name} must be in [0, 1)")
        if not 0.0 <= self.occlusion_probability <= 1.0:
            raise PerturbationError("occlusion_probability must be in [0, 1]")
        if self.command_latency_steps < 0 or self.command_latency_steps > 60:
            raise PerturbationError("command_latency_steps must be in [0, 60]")

    @property
    def config_hash(self) -> str:
        blob = json.dumps(asdict(self), sort_keys=True, separators=(",", ":")).encode()
        return "sha256:" + hashlib.sha256(blob).hexdigest()


@dataclass(frozen=True)
class SampledPerturbation:
    seed: int
    object_dx_m: float
    object_dy_m: float
    object_dyaw_rad: float
    camera_dx_m: float
    camera_dy_m: float
    camera_drot_rad: float
    depth_scale: float
    grasp_offset_m: float
    slot_clearance_delta_m: float
    friction_scale: float
    object_mass_scale: float
    occlusion_probability: float
    command_latency_steps: int
    observation_noise_rad: float

    def record(self) -> dict[str, Any]:
        return asdict(self)


def sample(config: PerturbationConfig) -> SampledPerturbation:
    """Draw one perturbation set from ``config.seed`` deterministically."""

    config.validate()
    rng = random.Random(config.seed)
    return SampledPerturbation(
        seed=config.seed,
        object_dx_m=rng.uniform(-config.object_xy_m, config.object_xy_m),
        object_dy_m=rng.uniform(-config.object_xy_m, config.object_xy_m),
        object_dyaw_rad=rng.uniform(-config.object_yaw_rad, config.object_yaw_rad),
        camera_dx_m=rng.uniform(-config.camera_translation_m, config.camera_translation_m),
        camera_dy_m=rng.uniform(-config.camera_translation_m, config.camera_translation_m),
        camera_drot_rad=rng.uniform(-config.camera_rotation_rad, config.camera_rotation_rad),
        depth_scale=1.0 + rng.uniform(-config.depth_scale_error, config.depth_scale_error),
        grasp_offset_m=rng.uniform(-config.grasp_offset_m, config.grasp_offset_m),
        slot_clearance_delta_m=rng.uniform(-config.slot_clearance_delta_m, config.slot_clearance_delta_m),
        friction_scale=1.0 + rng.uniform(-config.friction_scale, config.friction_scale),
        object_mass_scale=1.0 + rng.uniform(-config.object_mass_scale, config.object_mass_scale),
        occlusion_probability=config.occlusion_probability,
        command_latency_steps=config.command_latency_steps,
        observation_noise_rad=config.observation_noise_rad,
    )


def perturbed_object_center(scene: CellScene, sample_: SampledPerturbation) -> tuple[float, float, float]:
    x, y, z = scene.object_start.center_xyz
    return (x + sample_.object_dx_m, y + sample_.object_dy_m, z)


def perceived_object_center(
    scene: CellScene, sample_: SampledPerturbation, *, occluded: bool
) -> tuple[float, float, float] | None:
    """Camera-observed object centre; ``None`` when the target is occluded.

    The depth-scale and camera-translation errors are applied in the cell
    frame. This is a deliberately coarse perception model: it checks that a
    consumer *uses* the observation, not that a real camera would see it.
    """

    if occluded:
        return None
    x, y, z = perturbed_object_center(scene, sample_)
    return (
        x + sample_.camera_dx_m * sample_.depth_scale,
        y + sample_.camera_dy_m * sample_.depth_scale,
        z * sample_.depth_scale,
    )
