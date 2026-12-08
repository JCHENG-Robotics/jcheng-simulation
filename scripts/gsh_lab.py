#!/usr/bin/env python3
"""GSH-G1 grasp-stability laboratory: scene construction, logging, metrics.

Shared harness for the GSH-20261208-G1 experiments. It does not re-author the
robot: the arm, gripper, equality couplings and pad collision boxes all come
from the checked-in `piper_x_gripper.xml`. What this module adds is

  * a parametric tray / slot-plate body injected into `<worldbody>`,
  * pad-geometry variants (G0 original, G1 measured face, G2 rounded-edge),
  * a per-step state logger (Workstream A3),
  * the object-to-gripper relative transform T_E_O (Workstream A4),
  * phase drivers whose transitions are convergence-gated, never step-counted
    as the sole criterion (Workstream D2).

Coordinate conventions
----------------------
`T_B_E` is the arm base -> end-effector frame. The end-effector frame is the
`link6` body frame (the flange/tool frame the gripper is mounted on). `T_B_O`
is the arm base -> tray body frame. `T_E_O = inv(T_B_E) @ T_B_O`.

All numbers are simulation results from the checked-in model plus explicitly
labelled injected parameters. OFFLINE ONLY: no device, no CAN, no real motion.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from dataclasses import dataclass, field, asdict
from pathlib import Path

import numpy as np

# --------------------------------------------------------------------------
# Measured / declared parameters (provenance is recorded per run)
# --------------------------------------------------------------------------

#: Measured finger-pad contact face, mm (physical_parameters.yaml, PARAM-PAD-*).
PAD_FACE_MEASURED_MM = (55.25, 20.85)
#: Pad thickness: NOT measured. The v1.1 printed pad STL is 3 mm; that is a
#: model-CAD value, not a metrology result. Marked ASSUMED.
PAD_THICKNESS_ASSUMED_MM = 3.0
#: Recorded finger stroke, mm.
FINGER_STROKE_RECORDED_MM = 103.08
#: Modelled stroke from the MJCF gripper joint (0..0.1 m), mm.
FINGER_STROKE_MODEL_MM = 100.0

TRAY_MASS_KG = 0.069
TRAY_INERTIA = (5.366e-05, 1.0534e-04, 1.3674e-04)
TRAY_DIMS_MM = (128.0, 86.0, 44.0)
TRAY_WALL_MM = 5.6

#: Graded accuracy targets, pre-registered before the confirmatory campaign.
LEVELS_MM = {"A": 5.0, "B": 2.0, "C": 1.0, "D": 0.4}

#: IK waypoints for the tray at (0.34, 0, z), tool straight down, joint6 = 0.
#: Carried over from DTC-CRM so the baseline is the same arm pose.
WAYPOINTS = {
    "pre_grasp": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
    "grasp": [0.0, 1.75990, -1.16470, 1.06260, 0.0, 0.0],
    "lift": [0.0, 1.66990, -1.50020, 1.48810, 0.0, 0.0],
    "above_slot": [0.0, 1.12150, -0.97395, 1.51033, 0.0, 0.0],
    "retreat": [0.0, 1.12151, -0.97391, 1.51028, 0.0, 0.0],
    "pre_insert": [0.0, 1.16270, -0.70632, 1.20151, 0.0, 0.0],
    "insert": [0.0, 1.21731, -0.60668, 1.04726, 0.0, 0.0],
}
GRIPPER_OPEN = 0.1
GRIPPER_CLOSE = 0.0


# --------------------------------------------------------------------------
# Scene construction
# --------------------------------------------------------------------------


@dataclass
class PadVariant:
    """A finger-pad contact-geometry variant (Workstream B3).

    `shape`:
      "boxes"   two contiguous half-boxes (the checked-in G0 model)
      "box"     one flat rectangular pad of the measured face
      "capsule" a cylindrical pad along the long axis (rounded-edge idealisation)
    """

    key: str
    #: Full pad face dimensions in mm, (long axis along finger x, short along z).
    face_mm: tuple[float, float]
    thickness_mm: float
    provenance: str
    shape: str = "boxes"

    def fingerprint(self) -> str:
        payload = json.dumps(
            {
                "face_mm": [round(v, 4) for v in self.face_mm],
                "thickness_mm": round(self.thickness_mm, 4),
                "shape": self.shape,
            },
            sort_keys=True,
        )
        return hashlib.sha256(payload.encode()).hexdigest()[:16]


G0_ORIGINAL = PadVariant(
    key="G0",
    face_mm=(54.0, 20.0),  # 2 x box half-extent 13.5 mm / 10 mm
    thickness_mm=3.0,
    provenance="checked-in pads.xml: two 27x20x3 mm boxes (MuJoCo size is HALF-extent)",
    shape="boxes",
)

G1_MEASURED = PadVariant(
    key="G1",
    face_mm=PAD_FACE_MEASURED_MM,
    thickness_mm=PAD_THICKNESS_ASSUMED_MM,
    provenance=(
        "face 55.25x20.85 mm MEASURED; thickness 3.0 mm ASSUMED (v1.1 pad STL); "
        "mounting offset inherited from G0 (UNKNOWN/unmeasured)"
    ),
    shape="box",
)

G2_ROUNDED = PadVariant(
    key="G2",
    face_mm=PAD_FACE_MEASURED_MM,
    thickness_mm=PAD_THICKNESS_ASSUMED_MM,
    provenance=(
        "G1 face as a cylindrical pad (rounded-edge idealisation), "
        "ENGINEERING ASSUMPTION - not the real pad"
    ),
    shape="capsule",
)


def _pad_geom_xml(variant: PadVariant, *, friction: float, condim: int,
                  solref: str, priority: int = 1) -> str:
    """Return the pad collision `<geom>` lines for one finger body.

    The finger body frame has its grasp face at local z = 0 and the pad body
    extending to +z (see `custom/pads.xml`). The contact boxes therefore sit at
    z in [0, thickness] and the mounting offset in y is carried over unchanged
    from the original model because it was never measured.
    """
    mu = f'{friction} 0.005 0.0005'
    long_mm, short_mm = variant.face_mm
    half_y = 0.0100  # 20 mm mounting-offset direction, unchanged from G0
    y_center = -0.0121
    z_center = variant.thickness_mm / 2000.0
    half_z = variant.thickness_mm / 2000.0
    prefix = (
        f'friction="{mu}" condim="{condim}" solref="{solref}" '
        f'priority="{priority}" group="3" contype="1" conaffinity="1"'
    )

    if variant.shape == "boxes":
        half_x = 0.0135
        return "\n".join(
            f'<geom type="box" size="{half_x:.6f} {half_y:.6f} {half_z:.6f}" '
            f'pos="{sx * half_x:.6f} {y_center:.6f} {z_center:.6f}" quat="1 0 0 0" {prefix}/>'
            for sx in (-1, 1)
        )

    half_l = long_mm / 2000.0
    half_s = short_mm / 2000.0
    if variant.shape == "capsule":
        # Cylinder along the pad's long axis, centred at z = r so that its
        # lowest surface is tangent to z = 0, exactly where the flat pad's grasp
        # face was. The material then occupies z in [0, 2r], the pad thickness.
        r = half_z
        return (
            f'<geom type="capsule" size="{r:.6f} {max(half_l - r, 1e-4):.6f}" '
            f'fromto="{-(half_l - r):.6f} {y_center:.6f} {r:.6f} '
            f'{half_l - r:.6f} {y_center:.6f} {r:.6f}" {prefix}/>'
        )
    return (
        f'<geom type="box" size="{half_l:.6f} {half_s:.6f} {half_z:.6f}" '
        f'pos="0 {y_center:.6f} {z_center:.6f}" quat="1 0 0 0" {prefix}/>'
    )


def _strip_collision_pads(model_text: str) -> str:
    """Remove the original pad collision boxes from the two finger bodies.

    Only `group="3"` boxes are removed; the visual meshes (contype=0) and every
    other body are untouched.
    """
    out_lines = []
    for line in model_text.splitlines():
        stripped = line.strip()
        if stripped.startswith("<geom type=\"box\"") and 'group="3"' in stripped:
            continue
        out_lines.append(line)
    return "\n".join(out_lines)


TRAY_TEMPLATE = """
<body name="dtc_tray" pos="{x} {y} 0" quat="{qw} 0 0 {qz}">
  <freejoint/>
  <inertial pos="0 0 {com_z}" mass="{mass}" diaginertia="{ix} {iy} {iz}"/>
  <geom name="tray_floor" type="box" size="{hl} {hs} {hf}" pos="0 0 {hf}"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_py" type="box" size="{hl} {wt2} {hw}" pos="0 {oy} {wz}"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_ny" type="box" size="{hl} {wt2} {hw}" pos="0 -{oy} {wz}"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_px" type="box" size="{wt2} {ps} {hw}" pos="{ox} 0 {wz}"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
  <geom name="tray_wall_nx" type="box" size="{wt2} {ps} {hw}" pos="-{ox} 0 {wz}"
        friction="{mu} 0.005 0.0005" rgba="0.85 0.85 0.85 1"/>
</body>
"""

SLOT_TEMPLATE = """
<body name="dtc_plate" pos="{x} 0 0">
  <geom name="plate_floor" type="box" size="0.12 0.12 0.002" pos="0 0 -0.002"
        friction="1.0 0.02 0.001" rgba="0.55 0.55 0.6 1"/>
  <geom name="slot_wall_py" type="box" size="{hl} {th2} 0.020" pos="0 {oy} 0.020"
        friction="1.0 0.02 0.001" rgba="0.55 0.55 0.6 1"/>
  <geom name="slot_wall_ny" type="box" size="{hl} {th2} 0.020" pos="0 -{oy} 0.020"
        friction="1.0 0.02 0.001" rgba="0.55 0.55 0.6 1"/>
  <geom name="slot_wall_px" type="box" size="{th2} {ps} 0.020" pos="{ox} 0 0.020"
        friction="1.0 0.02 0.001" rgba="0.55 0.55 0.6 1"/>
  <geom name="slot_wall_nx" type="box" size="{th2} {ps} 0.020" pos="-{ox} 0 0.020"
        friction="1.0 0.02 0.001" rgba="0.55 0.55 0.6 1"/>
</body>
"""


def tray_xml(*, mu: float, mass: float = TRAY_MASS_KG,
             dims_mm: tuple[float, float, float] = TRAY_DIMS_MM,
             wall_mm: float = TRAY_WALL_MM,
             x: float = 0.34, y: float = 0.0,
             yaw_deg: float = 0.0) -> str:
    """Measured tray: 128 x 86 x 44 mm outer, 5.6 mm walls, open top, 69 g.

    MuJoCo box `size` is the HALF-extent, so every dimension below is halved
    explicitly. The floor is given the wall thickness (5.6 mm); the real floor
    thickness was never measured. Yaw is written as the body quaternion here,
    not patched into the serialised position afterwards.
    """
    long_m, short_m, height_m = (v / 1000.0 for v in dims_mm)
    wt = wall_mm / 1000.0
    half = math.radians(yaw_deg) / 2.0
    return TRAY_TEMPLATE.format(
        x=x, y=y, mu=mu, mass=mass,
        qw=math.cos(half), qz=math.sin(half),
        ix=TRAY_INERTIA[0], iy=TRAY_INERTIA[1], iz=TRAY_INERTIA[2],
        hl=long_m / 2.0,             # 64.0 mm half -> 128 outer
        hs=short_m / 2.0,            # 43.0 mm half -> 86 outer
        hf=wt / 2.0,                 # 2.8 mm half  -> 5.6 thick floor
        wt2=wt / 2.0,                # 2.8 mm half  -> 5.6 thick wall
        hw=(height_m - wt) / 2.0,    # 19.2 mm half -> wall from 5.6 to 44
        oy=short_m / 2.0 - wt / 2.0,  # 40.2 mm wall centre
        ox=long_m / 2.0 - wt / 2.0,   # 61.2 mm wall centre
        ps=short_m / 2.0 - wt,        # 37.4 mm half -> inner 74.8
        wz=(height_m + wt) / 2.0,     # 24.8 mm wall centre
        com_z=height_m / 2.0,
    )


def slot_xml(*, dims_mm: tuple[float, float] = (129.0, 87.0),
             wall_mm: float = 3.0, height_mm: float = 40.0,
             x: float = 0.18568) -> str:
    """Slot plate: 129 x 87 mm opening (0.5 mm/side over the 128 x 86 tray)."""
    long_m, short_m = (v / 1000.0 for v in dims_mm)
    th = wall_mm / 1000.0
    return SLOT_TEMPLATE.format(
        x=x,
        hl=long_m / 2.0 + th,          # wall outer reach
        ps=short_m / 2.0,
        th2=th / 2.0,
        ox=long_m / 2.0 + th / 2.0,
        oy=short_m / 2.0 + th / 2.0,
    )


@dataclass
class SceneConfig:
    """Everything that changes between experimental conditions."""

    pad: PadVariant = field(default_factory=lambda: G0_ORIGINAL)
    friction: float = 0.30
    tray_mu: float | None = None  # defaults to `friction`
    pad_condim: int = 6
    pad_solref: str = "0.01 1"
    pad_priority: int = 1
    tray_mass: float = TRAY_MASS_KG
    tray_x: float = 0.34
    tray_y: float = 0.0
    tray_yaw_deg: float = 0.0
    close_cmd: float = GRIPPER_CLOSE
    include_slot: bool = False
    #: False for the unloaded aperture audit: no tray means no grasp contact,
    #: so the measured gap is pure kinematics.
    include_tray: bool = True
    gravity: float = 9.81
    timestep: float = 0.001
    #: Optional self-centering insert geometry (Workstream G).
    centering_angle_deg: float | None = None
    #: Simulated clamp-force ceiling on the gripper actuator, N. None keeps the
    #: checked-in +-20 N. This is the only way to vary clamp force here, because
    #: the position servo is saturated at its forcerange in every grasp.
    close_forcerange: float | None = None

    def fingerprint(self) -> str:
        payload = json.dumps(
            {
                "pad": self.pad.key,
                "pad_fp": self.pad.fingerprint(),
                "friction": self.friction,
                "tray_mu": self.tray_mu if self.tray_mu is not None else self.friction,
                "pad_condim": self.pad_condim,
                "pad_solref": self.pad_solref,
                "pad_priority": self.pad_priority,
                "tray_mass": self.tray_mass,
                "tray_x": self.tray_x,
                "tray_y": self.tray_y,
                "tray_yaw_deg": self.tray_yaw_deg,
                "close_cmd": self.close_cmd,
                "include_slot": self.include_slot,
                "include_tray": self.include_tray,
                "gravity": self.gravity,
                "timestep": self.timestep,
                "centering_angle_deg": self.centering_angle_deg,
                "close_forcerange": self.close_forcerange,
            },
            sort_keys=True,
        )
        return hashlib.sha256(payload.encode()).hexdigest()[:16]


def model_dir() -> Path:
    here = Path(__file__).resolve().parent
    return here.parent / "pipelines" / "piper_x_mujoco" / "rjx" / "mujoco" / "models"


def base_model_path() -> Path:
    return model_dir() / "piper_x_gripper.xml"


def resolve_meshdir(model_text: str) -> str:
    """Rewrite the relative meshdir to an absolute path.

    Generated scenes live outside the model tree (runs/), so the relative
    `../../agx_arm_urdf` would not resolve. The override is recorded in every
    run manifest rather than silently changing the model.
    """
    marker = 'meshdir="../../agx_arm_urdf"'
    if marker not in model_text:
        return model_text
    abs_dir = (model_dir().parent.parent / "agx_arm_urdf").resolve()
    return model_text.replace(marker, f'meshdir="{abs_dir}"')


def build_model_text(cfg: SceneConfig) -> str:
    text = base_model_path().read_text()
    text = resolve_meshdir(text)
    text = _strip_collision_pads(text)
    mu_tray = cfg.tray_mu if cfg.tray_mu is not None else cfg.friction

    pad_lines = _pad_geom_xml(
        cfg.pad, friction=cfg.friction, condim=cfg.pad_condim,
        solref=cfg.pad_solref, priority=cfg.pad_priority,
    )
    if cfg.centering_angle_deg is not None:
        pad_lines += "\n" + _centering_xml(cfg.centering_angle_deg, cfg.friction)
    # Inject into both finger bodies, right after the pad mesh geom.
    for body in ("gripper_link1", "gripper_link2"):
        marker = f'<body name="{body}"'
        start = text.index(marker)
        insert_at = text.index("</body>", text.index('mesh="finger_pad"', start))
        text = text[:insert_at] + pad_lines + "\n" + text[insert_at:]

    tray = (
        tray_xml(mu=mu_tray, mass=cfg.tray_mass, x=cfg.tray_x, y=cfg.tray_y,
                 yaw_deg=cfg.tray_yaw_deg)
        if cfg.include_tray
        else ""
    )
    extra = tray + (slot_xml() if cfg.include_slot else "")
    text = text.replace("</worldbody>", extra + "</worldbody>")
    if cfg.close_forcerange is not None:
        fr = float(cfg.close_forcerange)
        idx = text.index('<position name="act_gripper"')
        end = text.index("/>", idx)
        head, tail = text[idx:end], text[end:]
        head = head.replace('forcerange="-20.0 20.0"', f'forcerange="{-fr} {fr}"')
        text = text[:idx] + head + tail
        # The inherited `gripper` joint carries its own -10..10 N limit, so an
        # actuator-only override cannot raise the clamp ceiling. Record the
        # joint-side limit as an explicit study override as well.
        text = re.sub(
            r'(<joint name="gripper"[^>]*?actuatorfrcrange=")-?\d+(?:\.\d+)?\s+-?\d+(?:\.\d+)?(")',
            rf'\g<1>{-fr:g} {fr:g}\g<2>',
            text,
        )
    return text


def _centering_xml(angle_deg: float, friction: float) -> str:
    """Shallow V centering insert on each pad (virtual mechanical design).

    Two inclined boxes per pad form a groove that opens away from the pad face.
    `angle_deg` is the half-angle from the pad normal. This is a SIMULATION
    CONCEPT; it does not represent the real pad.
    """
    a = math.radians(angle_deg)
    half_len = 0.0275
    half_thick = 0.0015
    # Each wing spans the pad width, inclined about the finger's long axis.
    wing_half = half_len * math.cos(a)
    y_mid = -0.0121
    z0 = 0.003
    out = []
    for sign in (-1, 1):
        # Wing surface rises from the pad plane toward the pad edges. Tilt
        # about the in-plane y axis so the contact face is inclined; rotating
        # about z (the pad normal) would only yaw two coplanar boxes.
        zc = z0 + wing_half * math.tan(a) * 0.5
        quat = f"{math.cos(a / 2):.9f} 0 {-math.sin(a / 2) * sign:.9f} 0"
        out.append(
            f'<geom type="box" size="{wing_half:.6f} 0.0100 {half_thick:.6f}" '
            f'pos="{sign * wing_half:.6f} {y_mid:.6f} {zc:.6f}" quat="{quat}" '
            f'friction="{friction} 0.005 0.0005" condim="6" solref="0.01 1" '
            f'priority="1" group="3" contype="1" conaffinity="1"/>'
        )
    return "\n".join(out)


def load_model(cfg: SceneConfig, out_dir: Path) -> tuple[object, Path]:
    import mujoco

    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f"scene_{cfg.fingerprint()}.xml"
    # Always regenerate: the fingerprint hashes configuration values, not the
    # scene builder or the base model, so a cached XML would silently outlive
    # a geometry or clamp-limit correction.
    text = build_model_text(cfg)
    if not path.exists() or path.read_text(encoding="utf-8") != text:
        path.write_text(text, encoding="utf-8")
    model = mujoco.MjModel.from_xml_path(str(path))
    return model, path


# --------------------------------------------------------------------------
# Kinematics helpers
# --------------------------------------------------------------------------


class Frames:
    """Named ids resolved once per model."""

    def __init__(self, model, mujoco):
        self.m = model
        self.mj = mujoco
        self.tray = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")
        self.ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
        self.tray_qadr = int(model.jnt_qposadr[model.body_jntadr[self.tray]])
        self.tray_vadr = int(model.jnt_dofadr[model.body_jntadr[self.tray]])


def force_stats(model, data, mujoco, fr: "Frames") -> dict:
    """Instantaneous finger-tray force chain from the MuJoCo contact frame.

    Contact frame convention: ``f[0]`` normal, ``f[1:3]`` friction,
    ``f[3:]`` torque. A torque is never reported as a tangential force.
    """
    n = 0
    nrm = tan = pen = 0.0
    single = 0.0
    for i in range(data.ncon):
        contact = data.contact[i]
        b1, b2 = int(model.geom_bodyid[contact.geom1]), int(model.geom_bodyid[contact.geom2])
        if fr.tray not in (b1, b2):
            continue
        name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b1) or ""
        name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b2) or ""
        if not (name1.startswith("gripper_link") or name2.startswith("gripper_link")):
            continue
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, force)
        n += 1
        normal = abs(float(force[0]))
        nrm += normal
        tan += float(np.linalg.norm(force[1:3]))
        single = max(single, normal)
        pen = max(pen, -float(contact.dist))
    return {
        "act": abs(float(data.actuator_force[6])),
        "nrm": nrm,
        "tan": tan,
        "pen": pen,
        "pairs": n,
        "single": single,
    }


def _merge_max(accumulator: dict, sample: dict) -> None:
    for key in ("act", "nrm", "tan", "pen", "pairs", "single"):
        accumulator[key] = max(accumulator[key], sample[key])


def pose(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def se3_log(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return (translation, rotation-vector) of a 4x4 transform."""
    R = T[:3, :3]
    tr = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    theta = math.acos(tr)
    if theta < 1e-9:
        w = np.zeros(3)
    elif abs(math.pi - theta) < 1e-6:
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.clip(np.diag(A), 0, None))
        w = axis / np.linalg.norm(axis) * theta
    else:
        w = theta / (2.0 * math.sin(theta)) * np.array(
            [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]
        )
    return T[:3, 3].copy(), w


def rel_pose(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.linalg.inv(a) @ b


# --------------------------------------------------------------------------
# State logging (Workstream A3)
# --------------------------------------------------------------------------


@dataclass
class StepRecord:
    t: float
    phase: str
    arm_q: list[float]
    arm_qd: list[float]
    grip_q: float
    grip_qd: float
    ctrl_grip: float
    act_force: float
    ee_pos: list[float]
    ee_quat: list[float]
    tray_pos: list[float]
    tray_quat: list[float]
    tray_vel: list[float]
    tray_omega: list[float]
    teo: list[float]  # 4x4 row-major, T_E_O
    n_finger_contacts: int
    finger_normal_force: float
    finger_tangential_force: float
    penetration_mm: float
    env_contacts: int


class RunLogger:
    """Bounded, decimated per-step logging.

    `decimate` records one sample every N physics steps; forces and contact
    counts are aggregated over the window so that decimation never hides a
    transient contact.
    """

    def __init__(self, model, data, mujoco, frames: Frames, decimate: int = 10):
        self.m = model
        self.d = data
        self.mj = mujoco
        self.f = frames
        self.decimate = decimate
        self.rows: list[StepRecord] = []
        self._win = {"n": 0, "nmax": 0, "nrm": 0.0, "tan": 0.0, "pen": 0.0,
                     "env": 0, "envmax": 0}

    def _contact_stats(self):
        """Finger-tray contact force aggregate plus non-finger tray contacts.

        `n_finger` counts pairs, `nrm` sums normal components and `tan` sums
        tangential magnitudes over the pairs. A sum of normals is NOT a grip
        rating (Workstream C5); it is reported as an aggregate only.
        """
        n_finger = 0
        nrm = 0.0
        tan = 0.0
        pen = 0.0
        env = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            b1 = int(self.m.geom_bodyid[c.geom1])
            b2 = int(self.m.geom_bodyid[c.geom2])
            if self.f.tray not in (b1, b2):
                continue
            f = np.zeros(6)
            self.mj.mj_contactForce(self.m, self.d, i, f)
            if b1 in self._fingers or b2 in self._fingers:
                n_finger += 1
                # mj_contactForce returns [normal, tangent1, tangent2, torque1,
                # torque2, torque3] in the contact frame. Normal force is f[0];
                # f[1:3] is friction; f[3:] is torque, not force.
                nrm += abs(float(f[0]))
                tan += float(np.linalg.norm(f[1:3]))
                pen = max(pen, -float(c.dist))
            else:
                env += 1
        return n_finger, nrm, tan, pen, env

    def setup(self):
        self._fingers = {
            self.mj.mj_name2id(self.m, self.mj.mjtObj.mjOBJ_BODY, n)
            for n in ("gripper_link1", "gripper_link2")
        }

    def step(self, phase: str):
        n, nrm, tan, pen, env = self._contact_stats()
        self._win["n"] += n
        self._win["nrm"] = max(self._win["nrm"], nrm)
        self._win["tan"] = max(self._win["tan"], tan)
        self._win["pen"] = max(self._win["pen"], pen)
        self._win["env"] += env
        # Keep the window's maximum simultaneous count as well as the sum: a
        # one-step contact must not disappear when the window is averaged.
        self._win["nmax"] = max(self._win.get("nmax", 0), n)
        self._win["envmax"] = max(self._win.get("envmax", 0), env)
        self._since = getattr(self, "_since", 0) + 1
        if self._since < self.decimate:
            return
        self._since = 0
        T_B_E = pose(self.d.xmat[self.f.ee].reshape(3, 3), self.d.xpos[self.f.ee])
        T_B_O = pose(self.d.xmat[self.f.tray].reshape(3, 3), self.d.xpos[self.f.tray])
        T_E_O = rel_pose(T_B_E, T_B_O)
        q = self.f.tray_qadr
        self.rows.append(
            StepRecord(
                t=round(float(self.d.time), 5),
                phase=phase,
                arm_q=[round(float(v), 6) for v in self.d.qpos[:6]],
                arm_qd=[round(float(v), 6) for v in self.d.qvel[:6]],
                grip_q=round(float(self.d.qpos[6]), 6),
                grip_qd=round(float(self.d.qvel[6]), 6),
                ctrl_grip=round(float(self.d.ctrl[6]), 6),
                act_force=round(float(self.d.actuator_force[6]), 5),
                ee_pos=[round(float(v), 6) for v in T_B_E[:3, 3]],
                ee_quat=[round(float(v), 6) for v in self.d.xquat[self.f.ee]],
                tray_pos=[round(float(v), 6) for v in T_B_O[:3, 3]],
                tray_quat=[round(float(v), 6) for v in self.d.xquat[self.f.tray]],
                tray_vel=[round(float(v), 6) for v in self.d.qvel[self.f.tray_vadr:self.f.tray_vadr + 3]],
                tray_omega=[round(float(v), 6) for v in self.d.qvel[self.f.tray_vadr + 3:self.f.tray_vadr + 6]],
                teo=[round(float(v), 6) for v in T_E_O.reshape(-1)],
                n_finger_contacts=int(self._win["nmax"]),
                finger_normal_force=round(self._win["nrm"], 5),
                finger_tangential_force=round(self._win["tan"], 5),
                penetration_mm=round(self._win["pen"] * 1000.0, 4),
                env_contacts=int(self._win["envmax"]),
            )
        )
        self._win = {"n": 0, "nmax": 0, "nrm": 0.0, "tan": 0.0, "pen": 0.0,
                     "env": 0, "envmax": 0}

    def to_json(self) -> list[dict]:
        return [asdict(r) for r in self.rows]


# --------------------------------------------------------------------------
# Phase execution
# --------------------------------------------------------------------------


@dataclass
class PhaseResult:
    name: str
    steps: int
    converged: bool
    reason: str
    duration_s: float
    tray_pos: list[float]
    tray_quat: list[float]
    teo: list[float]
    ee_pos: list[float]
    max_joint_err: float
    max_pad_force: float
    max_penetration_mm: float
    contacts: int
    grip_cmd: float = 0.0
    grip_achieved: float = 0.0
    grip_contact_limited: bool = False


@dataclass
class DriverConfig:
    """Convergence-gated phase driver (never fixed-step-only)."""

    joint_tol: float = 0.005  # rad
    settle_steps: int = 50
    velocity_tol: float = 1e-3
    timeout_factor: float = 3.0  # x nominal
    grip_tol: float = 1e-4
    #: A gripper that is blocked by the object can never reach its command, so
    #: it counts as settled when it is stationary. Position AND velocity are
    #: reported separately; neither is treated as the other.
    grip_vel_tol: float = 1e-3


def drive(
    model,
    data,
    mujoco,
    targets: list[float] | np.ndarray,
    gripper: float,
    *,
    nominal_steps: int,
    phase: str,
    logger: RunLogger | None = None,
    cfg: DriverConfig | None = None,
    min_steps: int = 100,
    mode: str = "settle",
    trace: list | None = None,
    trace_every: int = 5,
    command_filter=None,
) -> PhaseResult:
    """Drive the arm to `targets` and the gripper to `gripper`.

    mode="settle": the phase ends when joint error is under `joint_tol`, joint
    velocity is under `velocity_tol` and the gripper has reached `grip_tol`,
    sustained for `settle_steps`; or at `timeout_factor * nominal_steps`,
    whichever first. The timeout is always reported, never treated as success.

    mode="fixed": run exactly `nominal_steps` steps. Used only where a fixed
    duration is the experimental variable itself (e.g. a commanded hold), and
    the caller records which one it used.
    """
    cfg = cfg or DriverConfig()
    target = np.asarray(targets, dtype=float)
    data.ctrl[:6] = target
    data.ctrl[6] = gripper
    limit = int(nominal_steps if mode == "fixed" else nominal_steps * cfg.timeout_factor)
    stable = 0
    converged = False
    max_force = 0.0
    max_pen = 0.0
    contacts = 0
    trace_ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    trace_tray = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")
    for step in range(limit):
        if command_filter is not None:
            data.ctrl[:6] = command_filter(target)
        mujoco.mj_step(model, data)
        if logger is not None:
            logger.step(phase)
        if trace is not None and step % trace_every == 0:
            # Same realised-motion record as execute_targets, so the step
            # baseline is measurable and comparable with the smooth profiles.
            res = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, trace_ee, res, 0)
            trace.append({
                "k": step,
                "t": round(float(data.time), 6),
                "ee_pos": [round(float(v), 6) for v in data.xpos[trace_ee]],
                "ee_lin_vel": [round(float(v), 6) for v in res[3:]],
                "ee_ang_vel": [round(float(v), 6) for v in res[:3]],
                "tray_pos": [round(float(v), 6) for v in data.xpos[trace_tray]],
            })
        if step >= min_steps:
            max_force = max(max_force, abs(float(data.actuator_force[6])))
            contacts = max(contacts, data.ncon)
            if logger is not None and logger.rows:
                max_pen = max(max_pen, logger.rows[-1].penetration_mm)
            if mode == "settle":
                err = float(np.max(np.abs(data.qpos[:6] - data.ctrl[:6])))
                vel = float(np.max(np.abs(data.qvel[:6])))
                grip_err = abs(float(data.qpos[6]) - gripper)
                grip_vel = abs(float(data.qvel[6]))
                grip_ok = grip_err < cfg.grip_tol or grip_vel < cfg.grip_vel_tol
                if err < cfg.joint_tol and vel < cfg.velocity_tol and grip_ok:
                    stable += 1
                    if stable >= cfg.settle_steps:
                        converged = True
                        break
                else:
                    stable = 0
    converged = True if mode == "fixed" else converged
    ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    tray_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")
    T_B_E = pose(data.xmat[ee].reshape(3, 3), data.xpos[ee])
    T_B_O = pose(data.xmat[tray_id].reshape(3, 3), data.xpos[tray_id])
    T_E_O = rel_pose(T_B_E, T_B_O)
    return PhaseResult(
        name=phase,
        steps=step + 1,
        converged=converged,
        reason="converged" if converged else "timeout",
        duration_s=round(float(data.time), 4),
        tray_pos=[round(float(v), 6) for v in T_B_O[:3, 3]],
        tray_quat=[round(float(v), 6) for v in data.xquat[tray_id]],
        teo=[round(float(v), 6) for v in T_E_O.reshape(-1)],
        ee_pos=[round(float(v), 6) for v in T_B_E[:3, 3]],
        max_joint_err=round(float(np.max(np.abs(data.qpos[:6] - data.ctrl[:6]))), 5),
        max_pad_force=round(max_force, 4),
        max_penetration_mm=round(max_pen, 4),
        contacts=contacts,
        grip_cmd=round(float(gripper), 5),
        grip_achieved=round(float(data.qpos[6]), 5),
        grip_contact_limited=bool(abs(float(data.qpos[6]) - gripper) > cfg.grip_tol),
    )


# --------------------------------------------------------------------------
# Cartesian path execution for transport (Workstream F)
# --------------------------------------------------------------------------


class ArmKinematics:
    """Numerical IK on the MuJoCo arm, so trajectories are Cartesian-defined."""

    def __init__(self, model, mujoco, ee_body: str = "link6"):
        self.m = model
        self.mj = mujoco
        self.ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, ee_body)
        self.qadr = np.arange(6)

    def fk(self, q):
        d = self.mj.MjData(self.m)
        d.qpos[:6] = q
        self.mj.mj_kinematics(self.m, d)
        return d.xpos[self.ee].copy(), d.xmat[self.ee].reshape(3, 3).copy()

    def ik(self, target_pos, target_R, q0, iters: int = 300, tol: float = 1e-5):
        q = np.array(q0, dtype=float)
        d = self.mj.MjData(self.m)
        jacp = np.zeros((3, self.m.nv))
        jacr = np.zeros((3, self.m.nv))
        for _ in range(iters):
            d.qpos[:6] = q
            self.mj.mj_kinematics(self.m, d)
            self.mj.mj_comPos(self.m, d)
            e_p = target_pos - d.xpos[self.ee]
            Rcur = d.xmat[self.ee].reshape(3, 3)
            dR = target_R @ Rcur.T
            ang, axis = _axis_angle(dR)
            e_r = axis * ang
            err = np.concatenate([e_p, e_r])
            if np.linalg.norm(err) < tol:
                return q, True
            self.mj.mj_jacBody(self.m, d, jacp, jacr, self.ee)
            J = np.vstack([jacp[:, :6], jacr[:, :6]])
            lam = 0.02
            dq = J.T @ np.linalg.solve(J @ J.T + lam * np.eye(6), err)
            q = q + np.clip(dq, -0.2, 0.2)
            q = np.clip(q, self.m.jnt_range[:6, 0] + 1e-4, self.m.jnt_range[:6, 1] - 1e-4)
        return q, False


def _axis_angle(R):
    tr = np.clip((np.trace(R) - 1) / 2, -1, 1)
    ang = math.acos(tr)
    if ang < 1e-9:
        return 0.0, np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return ang, w / (2 * math.sin(ang))


def s_curve(s: float, order: int = 3) -> float:
    """Normalised time scaling on s in [0, 1].

    order 2 is the cubic `3s^2 - 2s^3`; it has non-zero endpoint acceleration and
    is kept only for the linear-corner comparison. order 3 is the quintic
    minimum-jerk polynomial; order 4 is the septic minimum-snap polynomial.
    """
    s = min(max(s, 0.0), 1.0)
    if order == 2:
        return s * s * (3 - 2 * s)
    if order == 3:
        return s * s * s * (10 - 15 * s + 6 * s * s)
    return s ** 4 * (35 - 84 * s + 70 * s * s - 20 * s ** 3)


PROFILE_ORDERS = {"minjerk": 3, "minsnap": 4}


def cartesian_targets(model, mujoco, q0, p1, R1, *, duration_s: float,
                      profile: str = "minjerk") -> tuple[np.ndarray, np.ndarray]:
    """Joint targets that make the end effector follow a Cartesian line.

    Returns (targets[nsteps, 6], achieved_ee_pos[nsteps, 3]). The interpolated
    pose is converted to joint targets with numerical IK up front, so what the
    position servo is asked to do is a smooth joint trajectory rather than a
    single step. `profile` selects the time scaling: "minjerk"/"minsnap" are
    jerk-limited; "linear" is a constant-velocity ramp with abrupt corners.
    """
    kin = ArmKinematics(model, mujoco)
    p0, R0 = kin.fk(np.asarray(q0, dtype=float))
    n = max(int(round(duration_s / model.opt.timestep)), 10)
    order = PROFILE_ORDERS.get(profile, 3)
    targets = np.zeros((n, 6))
    ee = np.zeros((n, 3))
    q = np.asarray(q0, dtype=float)
    for k in range(n):
        s = k / (n - 1)
        if profile == "linear":
            a = s
        else:
            a = s_curve(s, order)
        p = p0 + (np.asarray(p1) - p0) * a
        q, ok = kin.ik(p, R1, q, iters=80, tol=1e-6)
        targets[k] = q
        ee[k] = kin.fk(q)[0]
    return targets, ee


def execute_targets(model, data, mujoco, targets: np.ndarray, gripper: float,
                    *, phase: str, logger: RunLogger | None = None,
                    trace: list | None = None, trace_every: int = 5,
                    stop_when=None, command_filter=None) -> PhaseResult:
    """Step the physics while replaying precomputed joint targets.

    `trace` (optional) collects realised end-effector velocity so that
    acceleration and jerk are derived from the simulated motion, never from the
    commanded target (Workstream F2). A stop predicate is sampled after
    observing each physics step.
    """
    data.ctrl[:6] = targets[0]
    data.ctrl[6] = gripper
    ee = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "link6")
    tray_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "dtc_tray")
    max_force = 0.0
    max_pen = 0.0
    stopped = False
    for k in range(len(targets)):
        target = targets[k]
        data.ctrl[:6] = target if command_filter is None else command_filter(target)
        mujoco.mj_step(model, data)
        if logger is not None:
            logger.step(phase)
            if logger.rows:
                max_pen = max(max_pen, logger.rows[-1].penetration_mm)
        max_force = max(max_force, abs(float(data.actuator_force[6])))
        if trace is not None and k % trace_every == 0:
            res = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ee, res, 0)
            trace.append({
                "k": k,
                "t": round(float(data.time), 6),
                "ee_pos": [round(float(v), 6) for v in data.xpos[ee]],
                "ee_lin_vel": [round(float(v), 6) for v in res[3:]],
                "ee_ang_vel": [round(float(v), 6) for v in res[:3]],
                "tray_pos": [round(float(v), 6) for v in data.xpos[tray_id]],
            })
        if stop_when is not None and stop_when():
            stopped = True
            break
    T_B_E = pose(data.xmat[ee].reshape(3, 3), data.xpos[ee])
    T_B_O = pose(data.xmat[tray_id].reshape(3, 3), data.xpos[tray_id])
    T_E_O = rel_pose(T_B_E, T_B_O)
    return PhaseResult(
        name=phase,
        steps=k + 1,
        converged=True,
        reason="stop_condition" if stopped else "trajectory",
        duration_s=round(float(data.time), 4),
        tray_pos=[round(float(v), 6) for v in T_B_O[:3, 3]],
        tray_quat=[round(float(v), 6) for v in data.xquat[tray_id]],
        teo=[round(float(v), 6) for v in T_E_O.reshape(-1)],
        ee_pos=[round(float(v), 6) for v in T_B_E[:3, 3]],
        max_joint_err=round(float(np.max(np.abs(data.qpos[:6] - data.ctrl[:6]))), 5),
        max_pad_force=round(max_force, 4),
        max_penetration_mm=round(max_pen, 4),
        contacts=data.ncon,
        grip_cmd=round(float(gripper), 5),
        grip_achieved=round(float(data.qpos[6]), 5),
        grip_contact_limited=True,
    )


def motion_stats(trace: list, trace_dt: float, smooth_ms: float = 100.0) -> dict:
    """Peak / RMS end-effector velocity, acceleration and jerk from a trace.

    Velocity comes straight from the simulator. Acceleration and jerk are
    finite differences of the realised velocity, so they are dominated by
    solver-level ringing unless the signal is low-passed first; both the raw and
    the 50 ms-smoothed values are reported and the smoothed one is the number
    quoted in the report.
    """
    if len(trace) < 5:
        return {}
    v = np.array([row["ee_lin_vel"] for row in trace])
    p = np.array([row["ee_pos"] for row in trace])
    dt = trace_dt
    a_raw = np.gradient(v, dt, axis=0)
    j_raw = np.gradient(a_raw, dt, axis=0)
    win = max(int(round(smooth_ms / 1000.0 / dt)), 1)
    if win > 1 and len(v) > win:
        ker = np.ones(win) / win
        # Edge padding, not the zero padding of mode="same": a nonzero boundary
        # velocity would otherwise acquire a fake ramp, contaminating peak
        # acceleration and jerk.
        pad = win // 2
        smoothed = []
        for i in range(3):
            padded = np.pad(v[:, i], (pad, win - 1 - pad), mode="edge")
            smoothed.append(np.convolve(padded, ker, mode="valid"))
        v_s = np.array(smoothed).T
    else:
        v_s = v
    a_s = np.gradient(v_s, dt, axis=0)
    j_s = np.gradient(a_s, dt, axis=0)
    speed = np.linalg.norm(v, axis=1)
    return {
        "duration_s": round(float(trace[-1]["t"] - trace[0]["t"]), 4),
        "path_length_mm": round(float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1))) * 1000.0, 4),
        "peak_speed_mm_s": round(float(speed.max()) * 1000.0, 3),
        "rms_speed_mm_s": round(float(np.sqrt(np.mean(speed ** 2))) * 1000.0, 3),
        "peak_accel_mm_s2": round(float(np.linalg.norm(a_s, axis=1).max()) * 1000.0, 2),
        "peak_jerk_mm_s3": round(float(np.linalg.norm(j_s, axis=1).max()) * 1000.0, 1),
        "rms_accel_mm_s2": round(float(np.sqrt(np.mean(np.sum(a_s ** 2, axis=1)))) * 1000.0, 2),
        "peak_accel_raw_mm_s2": round(float(np.linalg.norm(a_raw, axis=1).max()) * 1000.0, 2),
        "peak_jerk_raw_mm_s3": round(float(np.linalg.norm(j_raw, axis=1).max()) * 1000.0, 1),
        "smooth_window_ms": smooth_ms,
    }


# --------------------------------------------------------------------------
# I/O
# --------------------------------------------------------------------------


class RunDir:
    def __init__(self, root: Path, run_id: str):
        self.run_id = run_id
        self.path = Path(root) / run_id
        self.path.mkdir(parents=True, exist_ok=True)

    def write(self, name: str, payload) -> Path:
        p = self.path / name
        p.write_text(json.dumps(payload, indent=2, sort_keys=False) + "\n")
        return p

    def write_text(self, name: str, text: str) -> Path:
        p = self.path / name
        p.write_text(text)
        return p


def environment_manifest(extra: dict | None = None) -> dict:
    import mujoco

    payload = {
        "python": os.sys.version.split()[0],
        "mujoco": mujoco.__version__,
        "numpy": np.__version__,
        "offline_only": True,
        "real_robot_access": False,
        "real_robot_safety_verified": "NO",
        "functional_safety_certified": "NO",
        "deployment_ready": "NO",
    }
    if extra:
        payload.update(extra)
    return payload


# --------------------------------------------------------------------------
# Canonical episode: pick -> lift -> settle -> hold -> transport -> settle
# --------------------------------------------------------------------------


@dataclass
class EpisodeSpec:
    """One experimental condition. Everything that varies between arms of an
    ablation lives here, so two runs differ only by the fields that differ."""

    pad: PadVariant = field(default_factory=lambda: G0_ORIGINAL)
    friction: float = 0.30
    pad_condim: int = 6
    pad_solref: str = "0.01 1"
    #: Virtual V centering insert half-angle, degrees. None keeps a flat pad.
    centering_angle_deg: float | None = None
    close_cmd: float = GRIPPER_CLOSE
    #: Simulation-study override of the gripper position gain (N/m). None keeps
    #: the checked-in kp = 200. Never a claim about the real actuator.
    close_stiffness: float | None = None
    #: Simulation-study clamp-force ceiling, N. None keeps the model's +-20 N.
    close_forcerange: float | None = None
    tray_mass: float = TRAY_MASS_KG
    tray_x: float = 0.34
    tray_y: float = 0.0
    tray_yaw_deg: float = 0.0
    #: Grasp pose offset applied on top of the nominal waypoint, metres/radians.
    grasp_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
    grasp_yaw_rad: float = 0.0
    #: "step" keeps the servo step response; "minjerk" replays a Cartesian
    #: minimum-jerk trajectory.
    lift_profile: str = "step"
    transport_profile: str = "step"
    lift_s: float = 1.2
    transport_s: float = 1.05
    hold_s: float = 0.5
    hold_settle: bool = True
    include_slot: bool = False
    drift_threshold_mm: float = 0.2
    settle_timeout: int = 6000
    #: Optional rigid-attachment control (must stay False; used only as a
    #: negative control that a weld "solves" the problem trivially).
    weld_grasp: bool = False

    def scene_config(self) -> SceneConfig:
        return SceneConfig(
            pad=self.pad, friction=self.friction, pad_condim=self.pad_condim,
            pad_solref=self.pad_solref, close_cmd=self.close_cmd,
            tray_mass=self.tray_mass, tray_x=self.tray_x, tray_y=self.tray_y,
            tray_yaw_deg=self.tray_yaw_deg, include_slot=self.include_slot,
            close_forcerange=self.close_forcerange,
            centering_angle_deg=self.centering_angle_deg,
        )

    def fingerprint(self) -> str:
        payload = json.dumps({k: (v.key if isinstance(v, PadVariant) else
                                 list(v) if isinstance(v, tuple) else v)
                              for k, v in asdict(self).items() if k != "pad"}, sort_keys=True)
        return hashlib.sha256((self.scene_config().fingerprint() + payload).encode()).hexdigest()[:16]


def _waypoint_with_offset(waypoint, offset_m, yaw_rad=0.0):
    """Apply a Cartesian pre-grasp offset to a joint waypoint.

    The offset is expressed in base coordinates (x, y, z) and converted back to
    joint space by IK on the same joint6 branch, so an offset scenario is the
    same arm pose perturbed rather than a different pose.
    """
    q = np.array(waypoint, dtype=float)
    if not any(offset_m) and yaw_rad == 0.0:
        return q
    model = _LAST_MODEL[0]
    mujoco = _LAST_MODEL[1]
    kin = ArmKinematics(model, mujoco)
    p, R = kin.fk(q)
    p = p + np.asarray(offset_m, dtype=float)
    if yaw_rad:
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        R = R @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    q2, ok = kin.ik(p, R, q, iters=400, tol=1e-7)
    return q2


_LAST_MODEL = [None, None]


def _phase_dict(p: PhaseResult) -> dict:
    return asdict(p)


def _decompose(rows) -> dict:
    by: dict[str, list] = {}
    for r in rows:
        by.setdefault(r.phase, []).append(r)
    out = {}
    for phase, rs in by.items():
        if len(rs) < 2:
            continue
        T0 = np.array(rs[0].teo).reshape(4, 4)
        T1 = np.array(rs[-1].teo).reshape(4, 4)
        tr, w = se3_log(rel_pose(T0, T1))
        out[phase] = {
            "object_drift_mm": round(float(np.linalg.norm(tr)) * 1000.0, 4),
            "object_drift_vec_mm": [round(float(v) * 1000.0, 4) for v in tr],
            "object_rotation_deg": round(float(np.degrees(np.linalg.norm(w))), 4),
            "peak_object_drift_mm": round(max(
                float(np.linalg.norm(np.array(r.teo).reshape(4, 4)[:3, 3] - T0[:3, 3]))
                for r in rs) * 1000.0, 4),
            "samples": len(rs),
        }
    return out


def _contact_summary(rows) -> dict:
    f = [r.finger_normal_force for r in rows]
    t = [r.finger_tangential_force for r in rows]
    return {
        "max_sum_normal_N": round(float(max(f)) if f else 0.0, 4),
        "median_sum_normal_N": round(float(np.median([v for v in f if v > 0] or [0.0])), 4),
        "max_sum_tangential_N": round(float(max(t)) if t else 0.0, 4),
        "max_penetration_mm": round(float(max(r.penetration_mm for r in rows)) if rows else 0.0, 4),
        "samples_with_contact": int(sum(1 for r in rows if r.n_finger_contacts > 0)),
        "samples": len(rows),
    }


def run_episode(spec: EpisodeSpec, out_dir: Path, *, decimate: int = 10,
                drift_only: bool = False, scene_loader=load_model,
                logger_type=RunLogger) -> tuple[dict, RunLogger]:
    """Run one complete pick/lift/hold/transport episode and return metrics.

    Phase boundaries are convergence-gated. The `settle` phase after the lift
    and after the transport exists so that no measurement is taken while the
    arm is still moving, and the hold slip is measured *after* that settle.
    """
    import mujoco

    cfg = spec.scene_config()
    model, path = scene_loader(cfg, out_dir / "scenes")
    _LAST_MODEL[0], _LAST_MODEL[1] = model, mujoco
    if spec.close_stiffness is not None:
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "act_gripper")
        model.actuator_gainprm[aid, 0] = spec.close_stiffness
        model.actuator_biasprm[aid, 1] = -spec.close_stiffness
    data = mujoco.MjData(model)
    fr = Frames(model, mujoco)
    log = logger_type(model, data, mujoco, fr, decimate=decimate)
    log.setup()
    for _ in range(1500):
        mujoco.mj_step(model, data)

    grasp_wp = _waypoint_with_offset(WAYPOINTS["grasp"], spec.grasp_offset, spec.grasp_yaw_rad)
    lift_wp = _waypoint_with_offset(WAYPOINTS["lift"], spec.grasp_offset, spec.grasp_yaw_rad)

    lift_tr, xport_tr = [], []
    phases: list[PhaseResult] = []
    phases.append(drive(model, data, mujoco, WAYPOINTS["pre_grasp"], GRIPPER_OPEN,
                        nominal_steps=5000, phase="pre_grasp", logger=log))
    phases.append(drive(model, data, mujoco, grasp_wp, GRIPPER_OPEN,
                        nominal_steps=5000, phase="descend", logger=log))
    tray_at_grasp = data.xpos[fr.tray].copy()
    ee_at_grasp = data.xpos[fr.ee].copy()
    phases.append(drive(model, data, mujoco, grasp_wp, spec.close_cmd,
                        nominal_steps=500, phase="close", logger=log, mode="fixed"))
    tray_after_close = data.xpos[fr.tray].copy()
    grasp_TEO = rel_pose(pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee]),
                         pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray]))

    kin = ArmKinematics(model, mujoco)
    if spec.lift_profile != "step":
        p_lift, _ = kin.fk(lift_wp)
        _, R_now = kin.fk(data.qpos[:6])
        tg, _ = cartesian_targets(model, mujoco, data.qpos[:6], p_lift, R_now,
                                  duration_s=spec.lift_s, profile="minjerk")
        phases.append(execute_targets(model, data, mujoco, tg, spec.close_cmd,
                                     phase="lift", logger=log, trace=lift_tr))
    else:
        phases.append(drive(model, data, mujoco, lift_wp, spec.close_cmd,
                            nominal_steps=5000, phase="lift", logger=log))
    # Settle at the lift waypoint before any static measurement.
    phases.append(drive(model, data, mujoco, lift_wp, spec.close_cmd,
                        nominal_steps=spec.settle_timeout, phase="lift_settle", logger=log))
    tray_lifted = data.xpos[fr.tray].copy()

    hold_steps = max(int(round(spec.hold_s / model.opt.timestep)), 1)
    phases.append(drive(model, data, mujoco, lift_wp, spec.close_cmd,
                        nominal_steps=hold_steps, phase="hold", logger=log, mode="fixed"))
    tray_held = data.xpos[fr.tray].copy()
    hold_TEO = rel_pose(pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee]),
                        pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray]))

    p_slot, R_slot = kin.fk(np.array(WAYPOINTS["above_slot"]))
    settle_target = list(WAYPOINTS["above_slot"])
    if spec.transport_profile == "step":
        phases.append(drive(model, data, mujoco, WAYPOINTS["above_slot"], spec.close_cmd,
                            nominal_steps=5000, phase="transport", logger=log,
                            trace=xport_tr))
    elif spec.transport_profile == "adaptive":
        ph, settle_target = _adaptive_transport(
            model, data, mujoco, fr, kin, p_slot, R_slot, spec.close_cmd,
            duration_s=spec.transport_s, logger=log, trace=xport_tr,
            threshold_mm=spec.drift_threshold_mm)
        phases.append(ph)
    else:
        tg, _ = cartesian_targets(model, mujoco, data.qpos[:6], p_slot, R_slot,
                                  duration_s=spec.transport_s, profile="minjerk")
        phases.append(execute_targets(model, data, mujoco, tg, spec.close_cmd,
                                     phase="transport", logger=log, trace=xport_tr))
        settle_target = [float(v) for v in tg[-1]]
    phases.append(drive(model, data, mujoco, settle_target, spec.close_cmd,
                        nominal_steps=spec.settle_timeout, phase="transport_settle", logger=log))
    tray_final = data.xpos[fr.tray].copy()
    ee_final = data.xpos[fr.ee].copy()
    final_TEO = rel_pose(pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee]),
                         pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray]))

    err = float(np.linalg.norm(tray_final[:2] - np.array([0.18568, 0.0]))) * 1000.0
    hold_tr, hold_w = se3_log(rel_pose(hold_TEO, final_TEO)) if False else (np.zeros(3), np.zeros(3))
    hold_slip = float(np.linalg.norm(tray_held - tray_lifted)) * 1000.0
    transport_drift = se3_log(rel_pose(hold_TEO, final_TEO))

    res = {
        "scene": str(path),
        "scene_fingerprint": cfg.fingerprint(),
        "spec": {k: (v.key if isinstance(v, PadVariant) else list(v) if isinstance(v, tuple) else v)
                 for k, v in asdict(spec).items() if k != "pad"},
        "pad": {"key": spec.pad.key, "face_mm": list(spec.pad.face_mm),
                "thickness_mm": spec.pad.thickness_mm,
                "provenance": spec.pad.provenance, "fingerprint": spec.pad.fingerprint()},
        "grasp": {
            "offset_mm": [round(float(v) * 1000.0, 4) for v in (tray_at_grasp - ee_at_grasp)],
            "tray_disp_during_close_mm": round(
                float(np.linalg.norm(tray_after_close - tray_at_grasp)) * 1000.0, 4),
            "teo_after_close": [round(float(v), 6) for v in grasp_TEO.reshape(-1)],
            "contact": _contact_summary([r for r in log.rows if r.phase == "close"]),
        },
        "lift": {
            "height_mm": round(float(tray_lifted[2] - tray_after_close[2]) * 1000.0, 4),
            "ee_height_mm": round(float(
                data.xpos[fr.ee][2] - ee_at_grasp[2]) * 1000.0, 4),
            "contact": _contact_summary([r for r in log.rows if r.phase in ("lift", "lift_settle")]),
        },
        "hold": {
            "duration_s": spec.hold_s,
            "slip_mm": round(hold_slip, 4),
            "slip_vertical_mm": round(float(tray_held[2] - tray_lifted[2]) * 1000.0, 4),
            "slip_horizontal_mm": round(
                float(np.linalg.norm(tray_held[:2] - tray_lifted[:2])) * 1000.0, 4),
            "contact": _contact_summary([r for r in log.rows if r.phase == "hold"]),
            "grasp_present": bool(
                _contact_summary([r for r in log.rows if r.phase == "hold"]).get(
                    "samples_with_contact", 0) > 0),
        },
        "transport": {
            "distance_mm": round(float(np.linalg.norm(tray_final[:2] - tray_lifted[:2])) * 1000.0, 4),
            "error_mm": round(err, 4),
            "dx_mm": round(float(tray_final[0] - 0.18568) * 1000.0, 4),
            "dy_mm": round(float(tray_final[1]) * 1000.0, 4),
            "dz_mm": round(float(tray_final[2] - tray_lifted[2]) * 1000.0, 4),
            "levels": {k: bool(err <= v) for k, v in LEVELS_MM.items()},
            "object_drift_mm": round(float(np.linalg.norm(transport_drift[0])) * 1000.0, 4),
            "object_rotation_deg": round(float(np.degrees(np.linalg.norm(transport_drift[1]))), 4),
            "motion": motion_stats(xport_tr, model.opt.timestep * 5) if xport_tr else {},
            "lift_motion": motion_stats(lift_tr, model.opt.timestep * 5) if lift_tr else {},
            "ee_final": [round(float(v), 6) for v in ee_final],
            "ee_error_x_mm": round(float(ee_final[0] - 0.185682) * 1000.0, 4),
        },
        "phases": [_phase_dict(p) for p in phases],
        "relative_motion": _decompose(log.rows),
        "contact_summary": _contact_summary(log.rows),
        "log_rows": len(log.rows),
        "all_phases_converged": all(p.converged for p in phases),
    }
    return res, log


def _adaptive_transport(model, data, mujoco, fr, kin, p_slot, R_slot, close_cmd, *,
                        duration_s, logger, trace, threshold_mm):
    """Slow the trajectory down when the measured T_E_O drift grows.

    The drift signal is the simulator's object state, i.e. ORACLE_DRIFT_SIGNAL;
    it is a diagnostic bound on what a perfect in-hand observer would allow, not
    a perception result.
    """
    n_table = 201
    q0 = data.qpos[:6].copy()
    p0, _ = kin.fk(q0)
    table = np.zeros((n_table, 6))
    q = q0.copy()
    for i in range(n_table):
        a = s_curve(i / (n_table - 1), PROFILE_ORDERS["minjerk"])
        q, _ = kin.ik(p0 + (p_slot - p0) * a, R_slot, q, iters=80, tol=1e-6)
        table[i] = q
    reference = rel_pose(pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee]),
                         pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray]))
    s = 0.0
    dt = model.opt.timestep
    base_rate = 1.0 / duration_s
    slowed = 0
    max_drift = 0.0
    k = 0
    while s < 1.0:
        data.ctrl[:6] = table[min(int(s * (n_table - 1)), n_table - 1)]
        data.ctrl[6] = close_cmd
        mujoco.mj_step(model, data)
        cur = rel_pose(pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee]),
                       pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray]))
        drift = float(np.linalg.norm(cur[:3, 3] - reference[:3, 3])) * 1000.0
        max_drift = max(max_drift, drift)
        rate = base_rate * (0.25 if drift > threshold_mm else 1.0)
        slowed += int(drift > threshold_mm)
        s += rate * dt
        if logger is not None:
            logger.step("transport")
        if trace is not None and k % 5 == 0:
            res6 = np.zeros(6)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, fr.ee, res6, 0)
            trace.append({"k": k, "t": round(float(data.time), 6),
                          "ee_pos": [round(float(v), 6) for v in data.xpos[fr.ee]],
                          "ee_lin_vel": [round(float(v), 6) for v in res6[3:]],
                          "ee_ang_vel": [round(float(v), 6) for v in res6[:3]],
                          "tray_pos": [round(float(v), 6) for v in data.xpos[fr.tray]]})
        k += 1
    data.ctrl[:6] = table[-1]
    T_B_E = pose(data.xmat[fr.ee].reshape(3, 3), data.xpos[fr.ee])
    T_B_O = pose(data.xmat[fr.tray].reshape(3, 3), data.xpos[fr.tray])
    return PhaseResult(
        name="transport", steps=k, converged=True,
        reason=f"adaptive: slowed {slowed} steps, max drift {max_drift:.3f} mm",
        duration_s=round(float(data.time), 4),
        tray_pos=[round(float(v), 6) for v in T_B_O[:3, 3]],
        tray_quat=[round(float(v), 6) for v in data.xquat[fr.tray]],
        teo=[round(float(v), 6) for v in rel_pose(T_B_E, T_B_O).reshape(-1)],
        ee_pos=[round(float(v), 6) for v in T_B_E[:3, 3]],
        max_joint_err=round(float(np.max(np.abs(data.qpos[:6] - table[-1]))), 5),
        max_pad_force=0.0, max_penetration_mm=0.0, contacts=data.ncon,
        grip_cmd=round(float(close_cmd), 5),
        grip_achieved=round(float(data.qpos[6]), 5), grip_contact_limited=True,
    ), [float(v) for v in table[-1]]
