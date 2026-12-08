# KIC-20261208-G1 — acceptance protocol (frozen before the confirmatory runs)

Status: **frozen 2026-12-08**, before the reference/engine comparisons in
`evidence/20261208_kic/`. This is an offline diagnostic protocol. It grants no
motion authority and does not certify physical calibration.

## 1. Questions

- **KIC-Q1** Does the recorded `1127-20` data use the same `RANGE_M100_100`
  recorder semantics as the reference capture stack?
- **KIC-Q2** Do the pinned URDF and the MuJoCo/Gazebo models describe the same
  kinematic chain at the same joint values?
- **KIC-Q3** Where do the model, firmware and recorder definitions disagree
  (limits, gripper closed gap, TCP), and which disagreements are identifiable?
- **KIC-Q4** After semantic correction, is an observation-only historical
  reconstruction internally consistent, and what remains unvalidated?

## 2. Data selection

| Role | Data | Use |
|---|---|---|
| Reference recorder mapping | `piper_20261129_085556_train` | Un-normalise raw frames; exact first-frame comparison against the canonical `own-real-piper_x-20261129-000004` |
| Target historical data | `1127-20` | Apply the mapping only as an inferred profile; no fitting |
| Structural check | canonical `own-real-piper_x-20261129-000004` | Replay/consistency only, already measured |
| Independent physical pose | none available | K2 remains BLOCKED |

No episode is deleted, clipped, resampled or re-timed by this protocol.
Timestamps are audited per episode because LeRobot v3 resets `timestamp` at
each episode boundary.

## 3. Candidate mappings

The candidates are fixed before evaluation:

1. `piper_m100_100_calibrated_v1` — raw `-100..100` through the recorder
   `MotorCalibration`, then radians; gripper `0..100` → `0..0.0995 m`.
2. `raw_degrees_hypothesis` — raw arm values as degrees, gripper as mm.
3. `raw_radians_hypothesis` — raw arm values as radians, gripper as mm.

Candidates are compared by domain validity and declared model/firmware limits.
They are **not** selected by minimising an end-effector error. No continuous
sign/offset search is performed in the confirmatory phase.

## 4. Metrics

For two poses in the same frame:

- translation error `e_t = ||p_ref - p_engine||` in metres;
- orientation error
  `e_R = acos(clamp((trace(R_ref^T R_engine) - 1)/2, -1, 1))` in radians.

Report per-link and per-configuration errors, maximum, mean, p95, and the
worst-case configuration. Also report gripper finger-origin separation, which
is a model definition, not a physical measurement.

## 5. Thresholds

| Comparison | Translation | Orientation | Rationale |
|---|---|---|---|
| Reference FK vs a second analytic evaluation of the same URDF | `1e-9 m` | `1e-9 rad` | Pure floating-point repeatability |
| Reference FK vs MuJoCo `mj_forward` on the same chain | `1e-4 m` | `1e-4 rad` | XML/quaternion serialisation and API precision; the MJCF stores quaternions at 6–7 significant digits |
| Reference FK vs Gazebo model state on the same chain | `1e-4 m` | `1e-4 rad` | URDF→SDF conversion and transport precision; declared before the run |
| Historical K1 joint-state reconstruction | exact state equality after the declared mapping | — | No numerical fitting; the mapping is deterministic |

A threshold may not be relaxed after seeing a result and then reported as the
original protocol. A failed threshold stays failed; a new threshold requires
a new protocol version and reason.

## 6. Calibration / validation separation

No kinematic parameter is fitted here, so there is no calibration/validation
split for the mapping. The identifiability section uses a fixed, pre-generated
matrix of legal configurations (seed `20261208`) and separate single-joint
perturbations. If a future step fits offsets, it must use episode-grouped
calibration data and untouched validation episodes; adjacent frames are never
treated as independent repeats.

## 7. Stop conditions

- If a model lacks an independently readable state path, the engine gate is
  `BLOCKED`, not `PASS`.
- If no independent historical pose observation exists, K2 is `BLOCKED`.
- If recorder provenance is absent, the target dataset mapping is `INFERRED`,
  even when the numerical mapping matches the reference stack exactly.
- Physics/contact differences are out of scope for KIC; they are handed to GSH
  and remain open.
