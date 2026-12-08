#!/usr/bin/env python3
"""KIC-20261208-G1: reference-FK reconstruction of canonical historical states.

Reads the canonical trajectories produced by
``jcheng-learning/scripts/kic_reconstruct_piper.py`` and evaluates them through
the independent URDF FK.  It also performs the K1 cross-check against MuJoCo
on the recorded canonical states.  It does not execute the recorded commands
in a controller and does not claim a physical trajectory match.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      /path/to/python-with-mujoco scripts/kic_historical_fk.py \
      --reconstruction /path/.../1127-20-reconstruction \
      --out evidence/20261208_kic/historical_fk.json
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import (  # noqa: E402
    KicChain,
    orientation_error,
    translation_error,
)

TRANSLATION_TOL_M = 1e-4
ORIENTATION_TOL_RAD = 1e-4
JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def _assets() -> tuple[Path, Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return (
        base / "piper_x_description.urdf",
        base / "piper_x_with_gripper_description.xacro",
        ROOT / "pipelines" / "piper_x_mujoco" / "rjx" / "mujoco" / "models" / "piper_x_gripper.xml",
    )


def _set_mujoco(model, data, values: np.ndarray) -> None:
    import mujoco

    for index, name in enumerate(JOINTS + ("gripper",)):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        data.qpos[model.jnt_qposadr[joint_id]] = float(values[index])
    for name, multiplier in (("gripper_joint1", 0.5), ("gripper_joint2", -0.5)):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id >= 0:
            data.qpos[model.jnt_qposadr[joint_id]] = float(values[6]) * multiplier
    mujoco.mj_forward(model, data)


def _mj_pose(data, model, body: str) -> np.ndarray:
    import mujoco

    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    pose = np.eye(4)
    pose[:3, 3] = data.xpos[body_id]
    pose[:3, :3] = data.xmat[body_id].reshape(3, 3)
    return pose


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--reconstruction", required=True)
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--mujoco-xml", default=None)
    parser.add_argument("--out", required=True)
    parser.add_argument("--no-mujoco", action="store_true")
    args = parser.parse_args()
    arm_default, gripper_default, mjcf_default = _assets()
    arm = Path(args.arm_urdf) if args.arm_urdf else arm_default
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else gripper_default
    mjcf = Path(args.mujoco_xml) if args.mujoco_xml else mjcf_default
    source = Path(args.reconstruction)
    manifest = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
    data = np.load(source / "canonical_trajectories.npz")
    chain = KicChain.from_urdf(arm, gripper)
    use_mujoco = not args.no_mujoco and mjcf.is_file()
    mujoco_model = mujoco_data = None
    if use_mujoco:
        try:
            import mujoco

            mujoco_model = mujoco.MjModel.from_xml_path(str(mjcf))
            mujoco_data = mujoco.MjData(mujoco_model)
        except ImportError:
            use_mujoco = False
    per_episode = []
    arrays: dict[str, np.ndarray] = {}
    k1_t: list[float] = []
    k1_r: list[float] = []
    frames_below_base = 0
    for episode in manifest["episodes"]:
        episode_id = episode["episode_id"]
        states = np.asarray(data[f"{episode_id}_state"], dtype=np.float64)
        timestamps = np.asarray(data[f"{episode_id}_timestamp"], dtype=np.float64)
        valid = np.asarray(data[f"{episode_id}_valid"], dtype=bool)
        ep_t: list[float] = []
        ep_r: list[float] = []
        link6 = np.zeros((len(states), 3))
        tool = np.zeros((len(states), 3))
        mid = np.zeros((len(states), 3))
        opening = np.zeros(len(states))
        for index, state in enumerate(states):
            values = {name: float(state[position]) for position, name in enumerate(JOINTS + ("gripper",))}
            poses = chain.forward(values)
            link6[index] = poses["link6"][:3, 3]
            tool[index] = poses["gripper_base"][:3, 3]
            observation = chain.gripper_observation(poses)
            mid[index] = observation["centre_m"]
            opening[index] = observation["finger_origin_separation_m"]
            if use_mujoco:
                _set_mujoco(mujoco_model, mujoco_data, state)
                for body, reference_pose in (
                    ("link6", poses["link6"]),
                    ("gripper_link1", poses["gripper_link1"]),
                    ("gripper_link2", poses["gripper_link2"]),
                ):
                    actual = _mj_pose(mujoco_data, mujoco_model, body)
                    et = translation_error(reference_pose, actual)
                    er = orientation_error(reference_pose, actual)
                    k1_t.append(et)
                    k1_r.append(er)
                    ep_t.append(et)
                    ep_r.append(er)
        arrays[f"{episode_id}_link6"] = link6.astype(np.float32)
        arrays[f"{episode_id}_gripper_base"] = tool.astype(np.float32)
        arrays[f"{episode_id}_finger_mid"] = mid.astype(np.float32)
        arrays[f"{episode_id}_opening"] = opening.astype(np.float32)
        arrays[f"{episode_id}_timestamp"] = timestamps.astype(np.float64)
        steps = np.linalg.norm(np.diff(link6, axis=0), axis=1) if len(link6) > 1 else np.zeros(0)
        below = int(np.count_nonzero(link6[:, 2] < 0.0))
        frames_below_base += below
        per_episode.append(
            {
                "episode_id": episode_id,
                "frames": len(states),
                "valid_frames": int(valid.sum()),
                "link6_z_min_m": float(link6[:, 2].min()),
                "link6_z_max_m": float(link6[:, 2].max()),
                "gripper_base_z_min_m": float(tool[:, 2].min()),
                "gripper_base_z_max_m": float(tool[:, 2].max()),
                "link6_path_length_m": float(steps.sum()) if steps.size else 0.0,
                "link6_max_step_m": float(steps.max()) if steps.size else 0.0,
                "frames_below_base_plane": below,
                "opening_min_m": float(opening.min()),
                "opening_max_m": float(opening.max()),
                "timestamp_monotonic": episode["timestamp_monotonic"],
                "state_invalid_frames": episode["state_invalid_frames"],
                "state_urdf_violations": episode["state_urdf_violations"],
                "state_firmware_violations": episode["state_firmware_violations"],
                "k1_translation_max_m": max(ep_t) if ep_t else None,
                "k1_orientation_max_rad": max(ep_r) if ep_r else None,
                "k1_samples": len(ep_t),
            }
        )
    np.savez_compressed(source / "historical_fk_trajectories.npz", **arrays)
    k1 = {
        "test_kind": "HISTORICAL_K1_RECONSTRUCTION",
        "description": "Canonical recorded states through reference FK and MuJoCo mj_forward.",
        "engine": "MuJoCo" if use_mujoco else "reference-only",
        "translation_max_m": max(k1_t) if k1_t else None,
        "translation_mean_m": float(np.mean(k1_t)) if k1_t else None,
        "orientation_max_rad": max(k1_r) if k1_r else None,
        "orientation_mean_rad": float(np.mean(k1_r)) if k1_r else None,
        "samples": len(k1_t),
        "threshold_translation_m": TRANSLATION_TOL_M,
        "threshold_orientation_rad": ORIENTATION_TOL_RAD,
        "verdict": "PASS"
        if k1_t and max(k1_t) <= TRANSLATION_TOL_M and max(k1_r) <= ORIENTATION_TOL_RAD
        else ("BLOCKED" if not k1_t else "FAIL"),
    }
    payload = {
        "schema": "jcheng.kic.historical_fk.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "dataset_fingerprint": manifest["dataset_fingerprint"]["fingerprint"],
        "mapping_fingerprint": manifest["mapping"]["fingerprint"],
        "mapping_applicability": manifest["mapping"]["applicability"],
        "model": {"fingerprint": chain.fingerprint, "arm_urdf": str(arm), "gripper_xacro": str(gripper)},
        "summary": {
            "episodes": len(per_episode),
            "frames": sum(item["frames"] for item in per_episode),
            "valid_frames": sum(item["valid_frames"] for item in per_episode),
            "frames_below_base_plane": frames_below_base,
            "state_urdf_violations": sum(item["state_urdf_violations"] for item in per_episode),
            "state_firmware_violations": sum(item["state_firmware_violations"] for item in per_episode),
            "link6_z_min_m": min(item["link6_z_min_m"] for item in per_episode),
            "link6_z_max_m": max(item["link6_z_max_m"] for item in per_episode),
            "opening_min_m": min(item["opening_min_m"] for item in per_episode),
            "opening_max_m": max(item["opening_max_m"] for item in per_episode),
        },
        "episodes": per_episode,
        "k1": k1,
        "k2": {
            "verdict": "BLOCKED",
            "reason": "No independent historical end-effector/object pose observation and no verified camera extrinsic + time sync for 1127-20.",
        },
        "k3": {
            "verdict": "BLOCKED",
            "reason": "1127-20 has no confirmed control mode/action semantics/session initial state; replaying measured states would be RECORDED_STATE_TRACKING_REFERENCE, not command reproduction.",
        },
        "limitations": [
            "The canonical mapping for 1127-20 is INFERRED, not recorder-verified.",
            "K1 verifies conversion and FK implementation, not physical accuracy.",
            "No Gazebo dynamic or contact comparison is included.",
            "Frames below z=0 are reported, not declared physically impossible.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(json.dumps({"summary": payload["summary"], "k1": k1, "k2": payload["k2"]["verdict"], "k3": payload["k3"]["verdict"]}, indent=2))
    return 0 if k1["verdict"] in {"PASS", "BLOCKED"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
