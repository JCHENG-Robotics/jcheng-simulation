"""Shared profile lookup for offline tests and the smoke CLI."""

from __future__ import annotations

from pathlib import Path

from ..profile import Profile, load_profile

ROOT = Path(__file__).resolve().parents[5]
PROFILE = ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots" / "robots" / "armpi_ultra" / "robot.yaml"


def load_default_profile() -> Profile:
    profile = load_profile(PROFILE)
    if profile.urdf is None or not profile.urdf.exists():
        raise RuntimeError("the armpi_ultra profile has no in-tree URDF")
    return profile
