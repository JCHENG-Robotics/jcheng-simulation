# KIC G1.2 — Studio integration status

Task: `TASK-KIC-20261208-G12-G2R1`

Decision: **stable CLI/API ready; no Studio production code changed.**

## 1. Why no direct Studio edit

`jcheng-studio` is on an active hardening/productization line with parallel
worktrees. G1.2 did not modify its backend, UI, motion path or existing
diagnostics surface. The task explicitly permits a stable CLI/API and offline
report interface when Studio integration is not mature.

## 2. Delivered interface

`jcheng-simulation/scripts/kic_diagnose.py`  
`jcheng-simulation/.../kic_diagnostics.py`

It is a read-only, Agent-free CLI:

```bash
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_diagnose.py \
  --dataset-audit /path/to/1127-20.audit.json \
  --reference-fk /path/to/reference_fk.json \
  --uncertainty /path/to/uncertainty.json \
  --mujoco /path/to/mujoco_consistency.json \
  --out-json /tmp/kic-diagnostic.json \
  --out-md /tmp/kic-diagnostic.md
```

It consumes existing KIC evidence; it does not read raw data, start ROS,
connect a device or apply a calibration.

## 3. Diagnostic content

- dataset root, fingerprint, episodes/frames;
- detected representation and state names;
- preferred mapping, applicability, source unit, gripper direction;
- candidate mapping status;
- model fingerprint, joint count and limits;
- zero link6 and gripper state; missing or incomplete reference FK is blocked;
- MuJoCo and Gazebo verdicts with a matching reference-model fingerprint;
- TCP candidate set and 1° zero-offset TCP p95;
- explicit blocked/unverified list;
- `PHYSICAL CALIBRATION = NO` in every report.

## 4. Example result

The 1127-20 report shows:

- representation `single_arm_7d`;
- mapping `piper_m100_100_calibrated_inverted_gripper_v1`, applicability
  `INFERRED`;
- MuJoCo PASS, Gazebo not provided;
- `DATASET_MAPPING_NOT_VERIFIED` and `GAZEBO_EVIDENCE_NOT_PROVIDED`;
- physical calibration `NO`.

## 5. Studio adoption path

1. Studio review accepts the evidence JSON paths as operator-side inputs.
2. A read-only Studio route imports `build_diagnostic_report` or invokes the
   CLI; it must not alter the existing motion path.
3. The route displays `blocked` and `physical_calibration=NO` unchanged.
4. No mock success state, no candidate calibration application, no device or
   DDS access is added.
5. Studio tests must treat missing evidence as `NOT_PROVIDED/BLOCKED`.

## 6. Status

`STUDIO DIAGNOSTIC INTERFACE = READY (CLI/API, OFFLINE)`  
`STUDIO PRODUCT INTEGRATION = NOT IMPLEMENTED / PENDING REVIEW`  
No Studio production motion logic was modified.
