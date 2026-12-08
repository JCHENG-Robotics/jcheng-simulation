# KIC G2 readiness update — G1.2

Task: `TASK-KIC-20260812-G12-G2R1`  
Status: **G2 OFFLINE READINESS = PARTIAL; physical calibration NOT authorized.**

## 1. What changed since G1.1

| Item | G1.2 result |
|---|---|
| 94 residual states | Image-level dedup reproduced; 586 drops, 94 unique-state drops; static states exact |
| Temporal effect | Native re-timing compresses timeline by 19.53 s total; 5 unique-state drops during gripper motion |
| 1127-20 recorder | Still no manifest/calibration; evidence recovery checklist issued |
| Bimanual data | Per-arm FK partial; left/right ambiguous; inter-arm extrinsic unknown |
| Solver | Multi-start consistent; Huber robust; held-out 0.402 mm / 0.373 mrad; covariance coverage 0.778/0.989/1.0 |
| Observation protocols | Minimal joint σ 0.0228 rad / TCP σ 3.91 mm; standard 0.0025 rad / 0.496 mm; high 0.000475 rad / 0.091 mm |
| Gazebo | Still BLOCKED; no joint setter/topic, mimic unsupported |
| Studio | Stable CLI/API diagnostic ready; production UI integration pending |
| Integration | Simulation G1/G1.1 and benchmark/ops merged; learning G1 merged, G1.1 #73 and research #54/#56 still open |

## 2. G2 admission criteria — current state

| Criterion | State |
|---|---|
| Recorder manifest/version and `MotorCalibration` for target session | **MISSING** |
| Independent 6D pose observations | **MISSING** |
| Physical TCP and base/tool extrinsic | **MISSING** |
| Physical gripper gap/direction | **MISSING** |
| Safe authorized pose set and hardware safety review | **NOT STARTED** |
| Frozen calibration/validation split | **PROTOCOL READY, NOT INSTANTIATED** |
| Held-out validation set | **MISSING** |

## 3. Readiness by component

| Component | Status |
|---|---|
| Canonical state contract | READY (candidate, local) |
| Reference FK | READY |
| MuJoCo kinematic consistency | READY |
| Gazebo SDFormat conversion | READY |
| Gazebo arbitrary-state runtime | BLOCKED |
| Calibration solver | VALIDATED SYNTHETICALLY |
| Identifiability/gauge analysis | READY |
| Uncertainty propagation | READY AS DECLARED RANGE |
| Independent observation protocol | READY |
| Bimanual per-arm reconstruction | PARTIAL |
| Bimanual relative pose | NOT VERIFIED |
| Studio diagnostic CLI/API | READY / UI PENDING |
| Physical calibration | **NO** |

## 4. Decision

| Item | Status |
|---|---|
| G2 OFFLINE READINESS | **PARTIAL** |
| G2 PHYSICAL START | **NO** |
| K1 | **PASS** |
| K2 | **BLOCKED** |
| K3 | **BLOCKED** |
| PHYSICAL KINEMATIC CALIBRATION | **NO** |
| GENERALIZED INFRASTRUCTURE | **VERIFIED SCOPE (PiPER X + synthetic 2-DOF adapter)** |
| REAL-ROBOT SAFETY VERIFIED | **NO** |
| FUNCTIONAL SAFETY CERTIFIED | **NO** |
| DEPLOYMENT READY | **NO** |

## 5. Minimum next evidence

1. `1127-20` recorder manifest + `MotorCalibration` + hardware identity.
2. A standard protocol set: 20 independent 6D poses, 0.5 mm / 2 mrad, plus
   ≥5 held-out poses.
3. Measured TCP (candidate 150 mm is physical but not independently validated).
4. Measured gripper closed/open gap and direction.
5. A safe, authorized pose set and separate hardware safety review.
6. A Gazebo joint setter/plugin if runtime equivalence is required.

## 6. Non-claims

- Synthetic solver success is not physical calibration.
- K1 reconstruction is not K2.
- Bimanual per-arm FK is not an inter-arm extrinsic.
- SDFormat conversion is not Gazebo runtime.
- The CLI diagnostic is not a calibration certificate.
