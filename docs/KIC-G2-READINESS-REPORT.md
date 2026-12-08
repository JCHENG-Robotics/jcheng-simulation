# KIC G2 readiness report

Task: `TASK-KIC-20261208-G1.1-G2R`  
Decision: **G2 OFFLINE READINESS = PARTIAL; physical calibration NOT authorized.**

## 1. Admission criteria

G2 physical calibration may start only when all of the following exist:

1. Recorder manifest/version and `MotorCalibration` for the target session.
2. An independently measured pose set with frame, clock, calibration and
   covariance provenance.
3. A physical TCP and base/tool extrinsic candidate with a measurement method.
4. A safe, explicitly authorized pose set and a per-session operator approval.
5. A calibration/validation split frozen before fitting.
6. A held-out validation set that is not reused for fitting.
7. A hardware safety review separate from this offline task.

## 2. What is ready

| Capability | Status |
|---|---|
| Canonical state contract (candidate v1) | READY (local, not yet interfaces-published) |
| PiPER X reference mapping | READY for the verified reference session |
| 1127-20 canonical K1 reconstruction | READY (mapping INFERRED) |
| Independent reference FK | READY |
| URDF/MuJoCo/SDFormat consistency | READY |
| Calibration solver (offsets/TCP/base) | READY in synthetic tests |
| Sign search and gauge analysis | READY |
| Uncertainty/sensitivity propagation | READY as declared ranges |
| Independent observation protocol | READY |
| Benchmark hooks | READY for the declared suites |
| GSH/OCM/DTC handoffs | READY |

## 3. What is not ready

| Blocker | Consequence |
|---|---|
| No 1127-20 recorder manifest/calibration | mapping remains INFERRED; cannot certify physical values |
| No independent historical pose | K2 BLOCKED |
| No command/control-mode proof | K3 BLOCKED |
| No physical TCP or gripper gap | physical calibration NO |
| No arbitrary-state Gazebo setter | Gazebo runtime gate BLOCKED |
| No hardware authorization/safety review | no real motion permitted |

## 4. Solver readiness

Synthetic results:

- identifiable fixed-base offsets + TCP recovered to **4.9e−4** max parameter
  error with 1e−4 noise;
- 3/32 outliers handled to **3.4e−4**;
- full 6D orientation diversity separates base/TCP (rank 12, condition 74);
- fixed-pose data leaves rank 6 and a condition of 6.1e15 — a gauge failure;
- sign search recovers the positive mask;
- poor excitation gives rank 6, not a false 9-parameter calibration.

These are synthetic, not physical, results.

## 5. Observation readiness

The three candidate protocols are defined in
`KIC-G2-INDEPENDENT-OBSERVATION-PROTOCOL.md`:

| Protocol | Rank | Max joint σ | Max TCP σ | Intended use |
|---|---:|---:|---:|---|
| minimal | 9 | 0.0228 rad | 3.91 mm | screening only |
| standard | 9 | 0.00248 rad | 0.493 mm | minimum bounded calibration study |
| high-confidence | 9 | 0.00047 rad | 0.090 mm | publication-grade candidate |

Position-only is rank 8; orientation-only is rank 4. Full 6D pose observation
is mandatory.

## 6. Decision

| Item | Status |
|---|---|
| G2 OFFLINE READINESS | **PARTIAL** |
| G2 PHYSICAL CALIBRATION START | **NO** |
| K2 INDEPENDENT HISTORICAL POSE | **BLOCKED** |
| K3 RECORDED-COMMAND DYNAMICS | **BLOCKED** |
| PHYSICAL KINEMATIC CALIBRATION | **NO** |
| REAL-ROBOT SAFETY VERIFIED | **NO** |
| DEPLOYMENT READY | **NO** |

## 7. Minimum next evidence package

1. one recorder manifest + calibration file for the target session;
2. one independent 6D pose set of at least 20 poses (standard protocol);
3. one physical TCP measurement with uncertainty;
4. one physical gripper closed/open gap measurement and a direction check;
5. one safe authorized session with separate operator approval;
6. one held-out pose set of at least 5 poses.

Until then, G2 remains offline readiness only.
