# KIC kinematic diagnostic

Offline/read-only. No motion authority.

## Dataset

- Root: `/media/jerichocheng/E344EDF7C74259F9/ckwdata/02-Areas-领域/PiPER-ums-piper-real-machine/datasets/1127-20`
- Fingerprint: `sha256:9d28574ba57ea12c5abe6709c73914288460e4e6bcf9580cccff7b29bf33bdee`
- Episodes/frames: 20 / 9600
- Representation: `single_arm_7d`
- State names: `['joint1.pos', 'joint2.pos', 'joint3.pos', 'joint4.pos', 'joint5.pos', 'joint6.pos', 'gripper.pos']`

## Mapping

- Preferred: `piper_m100_100_calibrated_inverted_gripper_v1` (EVALUATED)
- Applicability: **INFERRED**
- Source unit: `normalized_m100_100`
- Gripper inverted: `True`

## Model

- Fingerprint: `sha256:004c8d1277ce20288011eabf36111fb6c259ebe5aff96eedf08d51e3f473e80a`
- Joints: 12
- Zero link6: `[0.09663801909453429, 3.778696676240578e-09, 0.21680459040998976]`

## Engines

- MuJoCo: PASS (max 4.7430460166539644e-07 m / 8.885891148970165e-07 rad)
- Gazebo: NOT_PROVIDED (None)

## Uncertainty

- 1° zero-offset TCP p95: `0.020558603121557713` m
- TCP candidates are in the evidence JSON and are not selected here.

## Blocked / unverified

- `DATASET_MAPPING_NOT_VERIFIED`
- `GAZEBO_EVIDENCE_NOT_PROVIDED`

## Status

- Data semantics: **INFERRED**
- Reference FK: **READY**
- MuJoCo: **PASS**
- Gazebo: **NOT_PROVIDED_OR_BLOCKED**
- Physical calibration: **NO**

This is a diagnostic view of existing KIC evidence, not a calibration certificate.
