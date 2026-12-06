"""Declarative lab-cell scene for the offline ladder.

Every dimension below is either copied from an existing artifact in this
repository or marked as an engineering assumption. The scene is a functional
twin for sequencing and collision-envelope checks; it is not a metrology
model and it is not a calibrated camera rig. The provenance map is part of the
scene hash, so a changed assumption changes every recorded run identity.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Mapping

SCENE_SCHEMA = "jcheng.simulation.cell_scene.v1"

# Sources are repository-relative where an artifact exists.
_SOURCE_TABLE = "ros2_ws/src/jcheng_simulation_robots/robots/armpi_ultra/worlds/jcheng_lab.sdf"
_SOURCE_TRAY = "pipelines/piper_x_mujoco/wyt/mujoco/scenes/single_arm_tray.xml"
_SOURCE_URDF = "ros2_ws/src/jcheng_simulation_robots/robots/armpi_ultra/urdf/jcheng_armpi_sim.urdf.xacro"


class SceneError(ValueError):
    """The cell scene is malformed or internally inconsistent."""


@dataclass(frozen=True)
class Box:
    """Axis-aligned box in the cell frame; ``center`` is the geometric centre."""

    center_xyz: tuple[float, float, float]
    size_xyz: tuple[float, float, float]

    def validate(self, name: str) -> None:
        if len(self.center_xyz) != 3 or len(self.size_xyz) != 3:
            raise SceneError(f"{name}: expected 3-vectors")
        if not all(math.isfinite(value) for value in (*self.center_xyz, *self.size_xyz)):
            raise SceneError(f"{name}: non-finite value")
        if any(value <= 0.0 for value in self.size_xyz):
            raise SceneError(f"{name}: size must be positive")

    @property
    def top_z(self) -> float:
        return self.center_xyz[2] + self.size_xyz[2] / 2.0

    @property
    def bounds_2d(self) -> tuple[float, float, float, float]:
        x, y, _ = self.center_xyz
        sx, sy, _ = self.size_xyz
        return (x - sx / 2.0, x + sx / 2.0, y - sy / 2.0, y + sy / 2.0)


@dataclass(frozen=True)
class CellScene:
    name: str
    table: Box
    tray: Box
    shelf: Box
    shelf_slot_center_xyz: tuple[float, float, float]
    shelf_slot_size_xyz: tuple[float, float, float]
    object_start: Box
    object_yaw_rad: float
    camera_position_xyz: tuple[float, float, float]
    camera_look_at_xyz: tuple[float, float, float]
    camera_fov_deg: float
    workspace_min_xyz: tuple[float, float, float]
    workspace_max_xyz: tuple[float, float, float]
    provenance: Mapping[str, str] = field(default_factory=dict)
    schema: str = SCENE_SCHEMA

    def validate(self) -> None:
        if self.schema != SCENE_SCHEMA:
            raise SceneError(f"schema must be {SCENE_SCHEMA}")
        if not self.name.strip():
            raise SceneError("name must not be empty")
        for name in ("table", "tray", "shelf", "object_start"):
            getattr(self, name).validate(name)
        if len(self.shelf_slot_center_xyz) != 3 or len(self.shelf_slot_size_xyz) != 3:
            raise SceneError("shelf slot must be 3-vectors")
        if any(value <= 0.0 for value in self.shelf_slot_size_xyz):
            raise SceneError("shelf slot size must be positive")
        if not 0.0 < self.camera_fov_deg < 180.0:
            raise SceneError("camera fov must be in (0, 180) degrees")
        if not self._inside_workspace(self.object_start.center_xyz):
            raise SceneError("object_start is outside the workspace")
        if not self._inside_workspace(self.shelf_slot_center_xyz):
            raise SceneError("shelf slot is outside the workspace")
        if not self._inside_workspace(self.tray.center_xyz):
            raise SceneError("tray is outside the workspace")
        for axis in range(3):
            if not self.workspace_min_xyz[axis] < self.workspace_max_xyz[axis]:
                raise SceneError("workspace min must be below max on every axis")
        if self.camera_position_xyz == self.camera_look_at_xyz:
            raise SceneError("camera position equals look-at point")
        if not self.provenance:
            raise SceneError("provenance must record every dimension source")

    def _inside_workspace(self, point: tuple[float, float, float]) -> bool:
        return all(
            self.workspace_min_xyz[axis] <= point[axis] <= self.workspace_max_xyz[axis]
            for axis in range(3)
        )

    def canonical(self) -> dict[str, Any]:
        data = asdict(self)
        data["provenance"] = dict(sorted(self.provenance.items()))
        return data

    @property
    def scene_hash(self) -> str:
        blob = json.dumps(self.canonical(), sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
        return "sha256:" + hashlib.sha256(blob).hexdigest()


def default_cell_scene() -> CellScene:
    """The OCU functional cell. Dimensions are declarations, not measurements."""

    table = Box(center_xyz=(0.30, 0.0, 0.24), size_xyz=(0.42, 0.50, 0.02))
    tray = Box(center_xyz=(0.24, 0.10, 0.272), size_xyz=(0.128, 0.086, 0.044))
    shelf = Box(center_xyz=(0.24, -0.10, 0.31), size_xyz=(0.10, 0.08, 0.12))
    object_start = Box(center_xyz=(0.22, -0.02, 0.27), size_xyz=(0.04, 0.04, 0.04))
    provenance = {
        "table.size_xyz": f"copied from {_SOURCE_TABLE} (0.42 x 0.50 top, z=0.25)",
        "table.center_xyz": "derived from the jcheng_lab table pose (top surface z=0.25)",
        "tray.size_xyz": f"copied from the MuJoCo analysis tray variant {_SOURCE_TRAY} (0.128 x 0.086 x 0.044)",
        "tray.center_xyz": "engineering assumption: tray on the table top inside the URDF reach envelope",
        "shelf": "engineering assumption: shelf with a top-opening 0.08 x 0.06 m slot; not measured on the cell",
        "shelf_slot": "engineering assumption: top-opening slot centre 0.06 m above the table top; unmeasured",
        "object_start.size_xyz": "copied from the 0.04 m red cube in jcheng_lab.sdf",
        "object_start.center_xyz": "engineering assumption: pick point on the table inside the URDF reach envelope (x<=0.29 m)",
        "object_yaw_rad": "engineering assumption: 0 rad; the replayed task perturbs it",
        "camera_position_xyz": "engineering assumption: fixed side camera; the cell has no measured extrinsic",
        "camera_look_at_xyz": "engineering assumption: looks at the pick zone",
        "camera_fov_deg": "engineering assumption: 60 deg horizontal field of view",
        "workspace": "engineering assumption: reach envelope checked against the URDF TCP length",
        "robot_chain": f"parsed from {_SOURCE_URDF}",
    }
    scene = CellScene(
        name="ocu_lab_cell_v1",
        table=table,
        tray=tray,
        shelf=shelf,
        shelf_slot_center_xyz=(0.22, -0.10, 0.31),
        shelf_slot_size_xyz=(0.08, 0.06, 0.06),
        object_start=object_start,
        object_yaw_rad=0.0,
        camera_position_xyz=(0.0, -0.60, 0.55),
        camera_look_at_xyz=(0.22, 0.0, 0.27),
        camera_fov_deg=60.0,
        workspace_min_xyz=(0.08, -0.20, 0.10),
        workspace_max_xyz=(0.32, 0.20, 0.42),
        provenance=provenance,
    )
    scene.validate()
    return scene


def load_scene(path: str | Path) -> CellScene:
    """Load a scene JSON document; unknown fields are rejected."""

    data = json.loads(Path(path).read_text(encoding="utf-8"))
    expected = {field.name for field in CellScene.__dataclass_fields__.values()}  # type: ignore[attr-defined]
    unknown = set(data) - expected
    if unknown:
        raise SceneError(f"unknown scene fields: {sorted(unknown)}")
    for key in ("table", "tray", "shelf", "object_start"):
        if key in data:
            data[key] = Box(center_xyz=tuple(data[key]["center_xyz"]), size_xyz=tuple(data[key]["size_xyz"]))
    scene = CellScene(**data)
    scene.validate()
    return scene
