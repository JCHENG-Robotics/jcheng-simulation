# KIC G2 — independent observation protocol

Task: `TASK-KIC-20261208-G1.1-G2R`  
Status: **protocol readiness PASS; K2 remains BLOCKED; physical calibration NO.**

This document designs the independent observation evidence that G2 would need.
It is offline and synthetic only. It does not authorize robot motion and does
not define executable trajectories.

## 1. Admission principles

1. A model-generated FK pose is never independent ground truth.
2. A dataset cannot validate itself: the same recorder/state/FK chain cannot be
   both the input and the reference.
3. Every observation must carry a frame, clock domain, synchronization
   uncertainty, calibration revision and measurement covariance.
4. A kinematic candidate in simulation is not a physical measurement.
5. No calibration parameter is written to a production model or controller by
   this protocol.

## 2. Required observation record

| Field | Requirement |
|---|---|
| `observation_id` | unique |
| `robot_state_reference` | canonical state index/hash, not a synthetic FK output |
| `timestamp` + `clock_domain` | absolute or documented relative clock |
| `synchronization_uncertainty` | seconds, explicit |
| `measurement_device` | camera/laser tracker/CMM/touch probe etc. |
| `calibration_id` / `revision` | device and extrinsic calibration |
| `frame_id` | reference frame for the observed pose |
| `observed_position_m` | three finite values |
| `observed_orientation` | quaternion/matrix with convention |
| `position_covariance_m2` | 3×3 or scalar, explicit |
| `orientation_covariance_rad2` | 3×3 or scalar, explicit |
| `ground_truth_provenance` | independent source; not model FK |
| `independence_class` | independent / partially independent / model-derived |
| `quality_flags` | occlusion, sync, calibration, saturation, etc. |

A record with `independence_class=model-derived` is rejected for K2.

## 3. Synthetic observability results

`jcheng-simulation/evidence/20261208_kic_g11/observation_protocol.json`

| Protocol | Poses | Joint span | Position σ | Orientation σ | Rank | Condition | Max joint σ | Max TCP σ |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| minimal | 6 | 0.15 rad | 1 mm | 5 mrad | 9 | 3,276 | 0.0228 rad | 3.91 mm |
| standard | 20 | 0.30 rad | 0.5 mm | 2 mrad | 9 | 525 | 0.00248 rad | 0.493 mm |
| high-confidence | 50 | 0.40 rad | 0.2 mm | 1 mrad | 9 | 261 | 0.000470 rad | 0.090 mm |
| minimal position-only | 6 | 0.15 rad | 1 mm | — | 8 | 8.6e20 | not identifiable |
| minimal orientation-only | 6 | 0.15 rad | — | 5 mrad | 4 | undefined | not identifiable |

Interpretation:

- Full 6D pose observations are required; position-only leaves a rank deficiency
  and orientation-only is far worse.
- The minimal 6-pose protocol identifies rank 9 in the synthetic information
  matrix, but its worst-case joint-offset sigma is 0.0228 rad (1.31°) and its
  worst-case TCP-component sigma is 3.91 mm. A joint-angle sigma is not a
  displacement: the 3.91 mm TCP value is the metric bound, and it is not
  sufficient for a millimetre-level TCP or zero-offset claim.
- The standard protocol is the minimum candidate for a bounded physical study;
  the high-confidence protocol is the target for held-out validation.
- These are synthetic information results. They do not prove a physical
  experiment will achieve those sigmas.

## 4. Protocol definitions

### Minimal protocol

- 6 independent 6D poses.
- Joint span at least 0.15 rad around mid-range.
- Position uncertainty ≤1 mm (1σ); orientation ≤5 mrad.
- Use only to screen gross sign/zero errors.
- Cannot support TCP claims below ~2 cm.

### Standard protocol

- 20 independent 6D poses.
- Joint span at least 0.30 rad; include wrist orientation diversity.
- Position uncertainty ≤0.5 mm; orientation ≤2 mrad.
- Candidate for joint zero offsets and TCP at the millimetre level.
- Requires a held-out set of at least 5 poses not used in fitting.

### High-confidence research protocol

- 50 independent 6D poses.
- Joint span at least 0.40 rad; include near-limit but still valid poses.
- Position uncertainty ≤0.2 mm; orientation ≤1 mrad.
- Candidate for independent physical calibration and publication-grade
  uncertainty.
- Held-out validation must be a separate session or at least separate poses
  with no shared calibration fitting.

## 5. Calibration / validation separation

Before collection, use the [capture design check](KIC-G2-CAPTURE-DESIGN.md)
to review nominal pose diversity and reserve the two partitions.
Use the [offline intake](KIC-G2-OBSERVATION-INTAKE.md) to check and freeze the
standard protocol's fit and held-out membership before fitting.

- Fit only on the declared calibration poses.
- Freeze the candidate parameter vector and its covariance.
- Evaluate on held-out poses without refitting.
- Group by session; adjacent frames are not independent observations.
- Report held-out residuals and failure cases, not only fit residuals.

## 6. Failure criteria

- rank < 9 for the 9-parameter model;
- condition number > 1e6 after parameter normalization;
- max parameter sigma above the declared decision tolerance;
- held-out residual bias or a covariance-inconsistent residual distribution;
- any observation with `model-derived` independence;
- missing clock/calibration provenance;
- a pose set that is not physically safe or not independently reachable.

## 7. G2 readiness

- **Protocol readiness: PASS** — record schema, three protocols, information
  analysis and failure criteria are defined.
- **K2 independent historical pose: BLOCKED** — no historical observation
  meeting the admission rules exists.
- **Physical calibration: NO** — no real observation or robot session was used.
- **Required next evidence:** a recorder manifest/calibration for the target
  session, a physical observation set with independent provenance, a measured
  TCP, and a safe authorized pose set.
