#!/usr/bin/env python3
"""KIC-20261208-G1: separate gripper quantities and model opening.

The goal is not to pick a larger limit.  It is to stop one number
("gripper position") from standing in for command stroke, model gap, physical
pad-to-pad gap, one-finger travel and outer width at the same time.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_gripper_audit.py \
      --historical-audit ../jcheng-learning/.worktrees/kic-g1-learning/evidence/20261208_kic/1127-20.audit.json \
      --out evidence/20261208_kic/gripper_identity.json
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_kinematics import KicChain  # noqa: E402

SYSTEM_PROFILE = Path("/home/jerichocheng/01_Projects/jcheng-robotics/jcheng-system/configs/robots/piper_x/profile.yaml")


def _assets() -> tuple[Path, Path, Path]:
    root = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
    base = root / "piper_x" / "agx_arm_urdf-680fa925" / "piper_x" / "urdf"
    return (
        base / "piper_x_description.urdf",
        base / "piper_x_with_gripper_description.xacro",
        ROOT / "pipelines" / "piper_x_mujoco" / "rjx" / "mujoco" / "models" / "piper_x_gripper.xml",
    )


def _physical_gap_claims() -> dict[str, object]:
    text = SYSTEM_PROFILE.read_text(encoding="utf-8") if SYSTEM_PROFILE.is_file() else ""
    match = re.search(r"physical gap is closed\s*([0-9.]+)\s*mm\s*/\s*open\s*([0-9.]+)\s*mm", text)
    if not match:
        return {"closed_m": None, "open_m": None, "source": str(SYSTEM_PROFILE), "status": "NOT_FOUND"}
    return {
        "closed_m": float(match.group(1)) / 1000.0,
        "open_m": float(match.group(2)) / 1000.0,
        "source": str(SYSTEM_PROFILE),
        "status": "DECLARED_IN_PROFILE_COMMENT_NOT_INDEPENDENTLY_VERIFIED",
    }


def _mjcf_gripper(xml_path: Path) -> dict[str, object]:
    root = ET.parse(xml_path).getroot()
    equalities = []
    for equality in root.findall("equality"):
        for joint in equality.findall("joint"):
            equalities.append(
                {
                    "joint1": joint.get("joint1"),
                    "joint2": joint.get("joint2"),
                    "polycoef": joint.get("polycoef"),
                }
            )
    pads = []
    for body in root.findall(".//body"):
        if body.get("name") not in {"gripper_link1", "gripper_link2"}:
            continue
        for geom in body.findall("geom"):
            if geom.get("type") == "box" and geom.get("group") == "3":
                pads.append(
                    {
                        "body": body.get("name"),
                        "size": [float(value) for value in (geom.get("size") or "").split()],
                        "pos": [float(value) for value in (geom.get("pos") or "0 0 0").split()],
                        "friction": geom.get("friction"),
                        "condim": geom.get("condim"),
                    }
                )
    return {"equalities": equalities, "contact_boxes": pads}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--arm-urdf", default=None)
    parser.add_argument("--gripper-xacro", default=None)
    parser.add_argument("--mjcf", default=None)
    parser.add_argument("--historical-audit", default=None)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    arm_default, gripper_default, mjcf_default = _assets()
    arm = Path(args.arm_urdf) if args.arm_urdf else arm_default
    gripper = Path(args.gripper_xacro) if args.gripper_xacro else gripper_default
    mjcf = Path(args.mjcf) if args.mjcf else mjcf_default
    chain = KicChain.from_urdf(arm, gripper)
    openings = []
    for command in (0.0, 0.025, 0.05, 0.075, 0.0995, 0.1):
        observation = chain.gripper_observation(chain.forward({"gripper": command}))
        openings.append(
            {
                "command_m": command,
                "model_finger_origin_separation_m": observation["finger_origin_separation_m"],
                "centre_m": observation["centre_m"],
            }
        )
    mjcf_data = _mjcf_gripper(mjcf)
    pads = mjcf_data["contact_boxes"]
    footprint = None
    if pads:
        xs = [pad["pos"][0] - pad["size"][0] for pad in pads]
        xs += [pad["pos"][0] + pad["size"][0] for pad in pads]
        ys = [pad["pos"][1] - pad["size"][1] for pad in pads]
        ys += [pad["pos"][1] + pad["size"][1] for pad in pads]
        footprint = {"length_m": max(xs) - min(xs), "width_m": max(ys) - min(ys)}
    historical = None
    if args.historical_audit:
        audit = json.loads(Path(args.historical_audit).read_text(encoding="utf-8"))
        mapping_id = "piper_m100_100_calibrated_inverted_gripper_v1"
        candidate = audit["mapping_candidates"].get(mapping_id, {})
        historical = {
            "dataset_fingerprint": audit["dataset_fingerprint"]["fingerprint"],
            "mapping_id": mapping_id,
            "raw_gripper_min": audit["raw_ranges"]["gripper"]["min"],
            "raw_gripper_max": audit["raw_ranges"]["gripper"]["max"],
            "canonical_gripper_min_m": candidate.get("state_limits", {}).get("gripper", {}).get("min"),
            "canonical_gripper_max_m": candidate.get("state_limits", {}).get("gripper", {}).get("max"),
            "interpretation": "raw low = open, raw high = closed",
            "physical_calibration": "NO",
        }
    payload = {
        "schema": "jcheng.kic.gripper_identity.v1",
        "task": "KIC-20261208-G1",
        "offline_only": True,
        "hardware_access": False,
        "motion_authority": "none",
        "model": {
            "reference_fingerprint": chain.fingerprint,
            "master_joint": {
                "name": chain.joints["gripper"].name,
                "type": chain.joints["gripper"].kind,
                "axis_in_joint_frame": chain.joints["gripper"].axis,
                "lower_m": chain.joints["gripper"].lower,
                "upper_m": chain.joints["gripper"].upper,
            },
            "opening_definition": (
                "Euclidean distance between gripper_link1 and gripper_link2 body origins; "
                "the model contact-box inner faces are at those origins"
            ),
            "openings": openings,
            "mjcf": mjcf_data,
            "mjcf_pad_footprint_m": footprint,
        },
        "quantities": {
            "model_finger_origin_separation": "q_master, 0..0.1 m",
            "model_physical_gap": "NOT_CALIBRATED; equals q_master only under the zero-closed-gap model",
            "recorder_gripper_command": "raw 0..100 over 0.0995 m; not a gap",
            "sdk_reported_opening": "UNKNOWN in this task",
            "one_finger_travel": "UNKNOWN / definition of 103.08 mm not recorded",
            "outer_width": "UNKNOWN",
            "pad_to_pad_gap": "model gap reported; physical gap UNKNOWN",
            "measured_pad_face": {"length_m": 0.05525, "width_m": 0.02085, "source": "physical_parameters.yaml MEASURED"},
        },
        "physical_claims": _physical_gap_claims(),
        "historical_1127_20": historical,
        "measured_stroke_103_08_mm": {
            "value_m": 0.10308,
            "definition": "AMBIGUOUS",
            "possible_definitions": [
                "inner tip-to-tip gap at full open",
                "outer width of the two fingers",
                "total travel of one finger",
                "other unrecorded definition",
            ],
            "consequence": "Do not widen the URDF limit on this number alone.",
        },
        "discrepancies": [
            {
                "id": "KIC-GRIP-001",
                "kind": "closed-gap offset",
                "model": "0.0 m at q=0",
                "physical_claim": _physical_gap_claims()["closed_m"],
                "status": "UNRESOLVED",
                "effect": "A raw command or model q cannot be compared to a physical gap until the closed offset is measured.",
            },
            {
                "id": "KIC-GRIP-002",
                "kind": "contact footprint",
                "model": footprint,
                "measured": {"length_m": 0.05525, "width_m": 0.02085},
                "status": "MODEL_APPROXIMATION",
                "effect": "Two 27 x 20 mm boxes per finger under-cover the measured pad by ~1.25 x 0.85 mm; contact pressure is not calibrated.",
            },
            {
                "id": "KIC-GRIP-003",
                "kind": "recorded maximum vs measured stroke",
                "historical_canonical_min_m": historical["canonical_gripper_min_m"] if historical else None,
                "measured_stroke_m": 0.10308,
                "status": "AMBIGUOUS",
                "effect": "The recorder's 0..99.5 mm domain and the 103.08 mm caliper value are different quantities until the measurement definition is recorded.",
            },
        ],
        "verdict": "MODEL_MAPPING_READY" if all(item["model_finger_origin_separation_m"] is not None for item in openings) else "BLOCKED",
        "physical_gripper_calibration": "NOT_VERIFIED",
        "limitations": [
            "No physical gripper motion, force or gap measurement was taken in KIC.",
            "The 25.4/126.53 mm physical gap is a profile comment, not an independently verified measurement in this task.",
            "The gripper model uses a zero closed-gap convention; historical command columns are not physical gaps.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(payload["verdict"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
