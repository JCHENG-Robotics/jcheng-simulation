"""ROS-free offline execution ladder for the OCU Generation-1 work.

The package is deliberately importable without ROS. It provides the L0/L1/L3
backends, the lab-cell scene description, seeded perturbations and a headless
task runner. The Gazebo L2 plant remains in the robot launch; nothing here
connects to a device or publishes on a DDS domain.
"""

from .backends import (
    BackendInfo,
    HardwareAccessDenied,
    KinematicBackend,
    MockBackend,
    OfflineBackend,
    ReplayBackend,
    build_backend,
)
from .scene import SCENE_SCHEMA, CellScene, load_scene
from .task import TaskResult, run_cell_task

__all__ = [
    "BackendInfo",
    "CellScene",
    "HardwareAccessDenied",
    "KinematicBackend",
    "MockBackend",
    "OfflineBackend",
    "ReplayBackend",
    "SCENE_SCHEMA",
    "TaskResult",
    "build_backend",
    "load_scene",
    "run_cell_task",
]
