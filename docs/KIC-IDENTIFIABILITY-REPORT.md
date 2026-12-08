# KIC G1.1 — identifiability and uncertainty report

Task: `TASK-KIC-20261208-G1.1-G2R`  
Data: canonical `1127-20` reconstruction (mapping INFERRED) and synthetic
calibration/observation experiments. No physical calibration was performed.

## 1. Sign identifiability

Reproduced from G1 with the 64-mask search:

- 16 / 64 masks satisfy the firmware envelope and `z >= 0`;
- **J2 and J3 must be positive**;
- J1, J4, J5, J6 can be flipped without violating those constraints;
- no mask satisfies the narrower URDF limit as well, because 63 historical
  frames exceed the URDF J4 limit while remaining inside firmware.

Why J2/J3 are constrained: the data range maps to J2 0…117.7° and J3
−155.6…0°. Flipping either sign produces values outside the recorder/firmware
envelope (J2 negative, J3 positive).

Why J1/J4/J5/J6 are not: their historical ranges are far enough inside the
envelope that a sign flip remains valid, and the base-plane test does not
separate the alternatives. Additional constraints needed: independent
orientation observations or known postures.

**Verdict:** `SIGN_SET = NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA`.

## 2. Zero-offset identifiability

- 26 single-joint ±1°/±5° alternatives remain plausible under firmware + base.
- A J4 −5° offset would remove the 63 URDF-limit violations, but it is a
  model-limit-fitting counterexample and is **not adopted**.
- The Jacobian rank is 6 at all 300 sampled historical states; the motion is
  not rank-deficient. The issue is the absence of an independent pose, not a
  singular arm.

Sensitivity (historical states, 1° joint offset):

| Joint | Median TCP displacement per 1° | Max |
|---|---:|---:|
| J1 | 18.0 mm | 18.9 mm |
| J2 | 18.0 mm | 18.9 mm |
| J3 | 18.4 mm | 18.7 mm |
| J4 | 17.6 mm | 17.6 mm |
| J5 | 17.5 mm | 17.5 mm |
| J6 | 17.5 mm | 17.5 mm |

A declared 1° zero-offset uncertainty gives a **20.6 mm p95** TCP displacement
over the historical states; 0.25° gives 5.1 mm. This is a sensitivity range,
not a calibrated covariance.

**Verdict:** `ZERO_OFFSETS = NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA`.

## 3. Gauge freedoms and coupling

- Position-only base/TCP translation at a **fixed orientation**: rank **3**;
  only the sum of base and TCP translation is observable there. This is not a
  universal statement: stacking poses with different flange orientations raises
  the stacked rank toward **6** (the translation blocks become `[R_i, I]`), so
  the gauge conclusion is restricted to fixed-orientation observations.
  Separating base and TCP otherwise needs orientation diversity or an external
  base reference.
- Synthetic fixed-pose 6D calibration: rank **6**, condition **6.1e15**; the
  low residual is a gauge artifact.
- Synthetic full-orientation 6D calibration: rank **12**, condition **74**;
  base and TCP become separable when orientation diversity is present.
- The calibration engine's TCP offset is applied in the `link6` frame; a
  world-frame TCP offset would be a different, non-physical parameterization.

**Verdict:** base/TCP coupling is structural for fixed-orientation position-only observations, not a solver bug.

## 4. TCP candidate discrimination

Candidates: 0.1425, 0.1500, 0.1065 m along `link6` z.

| Pair | Median separation |
|---|---:|
| 0.1425 vs 0.1500 | 7.5 mm |
| 0.1425 vs 0.1065 | 36.0 mm |
| 0.1500 vs 0.1065 | 43.5 mm |

- Orientation-only observations cannot distinguish any pair (orientation is
  identical).
- Position-only observations require uncertainty below the pair separation;
  a 7.5 mm pair needs sub-7.5 mm accuracy, and the standard protocol's 2.5 mm
  parameter sigma is marginal.
- Full 6D observations with varied orientation can separate the candidates,
  but only if the physical TCP is actually one of the candidates.

**Verdict:** `TCP = NOT_IDENTIFIABLE_WITHOUT_INDEPENDENT_POSE`.

## 5. Synthetic solver evidence

`evidence/20261208_kic_g11/calibration_synthetic.json`

| Case | Rank | Condition | Max parameter error |
|---|---:|---:|---:|
| identifiable fixed base | 9 | 45.9 | 4.9e−4 |
| base/TCP full diversity | 12 | 74.5 | 6.6e−4 |
| base/TCP fixed pose | 6 | 6.1e15 | 0.127 |
| outlier robust (3/32) | 9 | 50.2 | 3.4e−4 |
| poor excitation (fixed pose) | 6 | 3.6e4 | 0.024 |
| sign search | — | — | positive mask wins |

The synthetic recovery succeeds only when the parameters are identifiable and
the excitation is adequate. A low residual with rank < parameter count is not a
calibration.

## 6. Uncertainty propagation

| Declared joint σ | TCP p95 | TCP max |
|---|---:|---:|
| 0.25° | 5.1 mm | 9.5 mm |
| 0.5° | 10.3 mm | 24.7 mm |
| 1.0° | 20.6 mm | 40.6 mm |
| 2.0° | 41.2 mm | 89.4 mm |

These are **bounded sensitivity ranges**, not probability intervals. They show
that sub-millimetre placement cannot be claimed from an uncalibrated zero map.

## 7. Observation requirements

The synthetic information analysis (`KIC-G2-INDEPENDENT-OBSERVATION-PROTOCOL.md`)
shows:

- full 6D observation is required; position-only rank 8, orientation-only rank 4;
- 6 poses identify rank 9 but give 22.8 mm worst parameter sigma;
- 20 poses give 2.5 mm; 50 poses give 0.47 mm under the declared noise;
- orientation diversity is what separates base and TCP translation.

## 8. Verdicts

| Parameter | Status |
|---|---|
| Joint ordering | DOCUMENTED by names; physical order not independently observed |
| Unit mapping | VERIFIED reference; INFERRED for 1127-20 |
| Joint signs | NOT_IDENTIFIABLE |
| Joint zero offsets | NOT_IDENTIFIABLE |
| Base translation | NOT_IDENTIFIABLE without orientation/external frame |
| TCP | NOT_IDENTIFIABLE without independent pose |
| Gripper direction | INFERRED for 1127-20; no independent finger observation |
| Physical calibration | NO |

## 9. Required next evidence

1. Recorder manifest and `MotorCalibration` for 1127-20.
2. Independent 6D pose observations with frame/clock/calibration provenance.
3. A measured TCP and base-to-cell transform.
4. A gripper video/force observation resolving direction and gap.
5. A safe, authorized pose set for a physical G2 session.
