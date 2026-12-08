# KIC G1.1 — evidence closure and G2 readiness report

**Task:** `TASK-KIC-20261208-G1.1-G2R`  
**Predecessor:** `TASK-KIC-20261208-G1`  
**Status:** G1.1 evidence closure **PASS** · G2 offline readiness **PARTIAL** ·
K1 **PASS** · K2 **BLOCKED** · K3 **BLOCKED** · physical calibration **NO**.

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

No device, CAN, serial or robot DDS domain was opened. Gazebo ran in isolated
partitions and was killed by its own PID. Raw data and G1 evidence were not
modified.

---

## 1. Executive summary

G1.1 closes the G1 evidence questions that can be closed offline:

- The **94 "residual" states are not mapping errors**. The canonical native
  state sequence is an exact ordered subsequence of the mapped reference raw
  sequence: **25,541 / 25,541** native states match in order with **0.0**
  maximum residual. The raw data has 586 skipped frames, exactly the documented
  image dedup; 94 skipped frames have a unique state and 492 duplicate one.
- Ten accessible PiPER X datasets are inventoried. One is canonical SI, one
  raw mapping is verified, eight raw datasets are INFERRED/UNKNOWN.
- The DTC-CRM `1127-20` degree claim is corrected and its release-pose cluster
  is revalidated in physical units. The cluster conclusion survives; the old
  numeric values/units do not.
- A candidate canonical kinematic contract, a synthetic calibration solver,
  and an independent observation protocol now exist.
- Identifiability is quantified: 16 signs, 26 offsets, base/TCP gauge, TCP
  candidate separations and sensitivity ranges.
- Gazebo arbitrary-state runtime remains reproducibly **BLOCKED**: no joint
  setter service/topic; `set_pose` is `gz.msgs.Pose`, not joint state; Bullet
  Featherstone does not create mimic constraints.
- Two new benchmark suites pass: calibration behavior 6/6, historical lineage
  94/94.

G2 physical calibration is **not** ready: no recorder manifest/calibration for
1127-20, no independent pose, no physical TCP/gripper gap, no authorized
hardware session. K2/K3 remain blocked.

---

## 2. Actual repository state

G1 PRs at G1.1 admission:

| PR | Head | State | CI | Merge |
|---|---|---|---|---|
| simulation #24 | `ccb04fa` | open | success | not merged |
| learning #72 | `92755d7` | open | success | not merged |
| benchmark #23 | `49a3a93` | open | success | not merged |
| research #54 | `600a664` | open | success | not merged |
| ops #65 | `2907083` | merged | success | merge `572d6b5` |

G1.1 branches are named `kic/g1.1-g2r-20261208` and stacked on the four open G1
heads; ops is based on merged main. No G1 branch was reset or overwritten.
The G1 evidence baseline is in `docs/KIC-G1-EVIDENCE-BASELINE.md`.

---

## 3. G1 findings — confirmed, corrected, superseded

| G1 finding | G1.1 result |
|---|---|
| 1127-20 normalized arm mapping | CONFIRMED; K1 remains PASS |
| 26,033 / 26,127 five-decimal matches | **CORRECTED**: the 94 are dedup-skipped unique states; 0 mapping residual |
| DTC degree/mm claim | **SUPERSEDED** |
| DTC "no sign convention physical" | **SUPERSEDED** |
| release station cluster | **REVALIDATED** in degrees; raw values were mislabeled |
| gripper direction inverted for 1127-20 | CONFIRMED as INFERRED |
| J4 −5° offset counterexample | NOT ADOPTED |
| K1 | PASS |
| K2 / K3 | BLOCKED |
| Gazebo runtime | BLOCKED, now with a reproducible interface probe |

---

## 4. The 94 residual states

`jcheng-learning/evidence/20261208_kic/residual_analysis.json`

| Quantity | Value |
|---|---:|
| Raw reference frames | 26,127 |
| Native canonical frames | 25,541 |
| Native states matched in order | **25,541** |
| Native states unmatched | **0** |
| Maximum matched absolute residual | **0.0** |
| Skipped raw frames | 586 |
| Skipped, duplicate state elsewhere | 492 |
| Skipped, unique state | 94 |
| Unique skipped episodes | 30 of 51 |
| Unique-state run lengths | all 94 isolated (run = 1) |
| All skipped-frame bursts | up to 15 frames; duplicates dominate |

The 94 unique skipped states have nearest-native signed differences with median
0.000 for every joint; the largest nearest-neighbour distance is 0.0149 rad
(J5). These are near-duplicate frames dropped by the image dedup, not a
calibration or conversion defect.

The 26,127 raw, 25,541 native and 9,600 target frames are different
populations; no proportion is compared across them.

---

## 5. Historical data inventory

`jcheng-learning/evidence/20261208_kic/historical_dataset_inventory.json`

| Dataset | Episodes | Frames | Status |
|---|---:|---:|---|
| `1119` | 100 | 90,268 | RAW_BIMANUAL_14D_INFERRED |
| `1123-50` | 50 | 45,363 | RAW_BIMANUAL_14D_INFERRED |
| `1124-100` | 101 | 63,241 | RAW_BIMANUAL_14D_INFERRED |
| `1127` | 86 | 44,879 | RAW_NORMALIZED_7D_INFERRED |
| `1127-20` | 20 | 9,600 | RAW_NORMALIZED_7D_INFERRED |
| `1127-merged-local` | 106 | 54,479 | RAW_NORMALIZED_7D_INFERRED |
| `piper_20261127_194139` | 9 | 6,088 | RAW_NORMALIZED_7D_INFERRED |
| `piper_20261127_215127.bak` | 22 | 9,662 | RAW_NORMALIZED_7D_INFERRED |
| `piper_20261129_085556_train` | 51 | 26,127 | RAW_NORMALIZED_7D_VERIFIED |
| `own-real-piper_x-20261129-000004` | 51 | 25,541 | CANONICAL_SI_VERIFIED |

Full semantics, missing metadata and statistical-unit warnings are in
`jcheng-learning/docs/KIC-HISTORICAL-DATA-AUDIT.md`.

---

## 6. Historical impact

`docs/KIC-HISTORICAL-IMPACT-REPORT.md`

- **AFFECTED:** DTC historical section, dataset identification doc,
  `dtc_ums1127_events.py` `release_state_deg`, DTC release evidence.
- **SUPERSEDED:** the degree/mm and "unphysical under all signs" claims.
- **REVALIDATED:** release station cluster; physical-degree median
  `[2.014, 85.855, −83.479, 84.416, 0.000, 15.949]`, RMS 1.15–7.24°.
- **POTENTIALLY_AFFECTED:** the generic own-real importer if applied to 1127-20
  without the inverted gripper profile; other 1127-family datasets.
- **UNAFFECTED:** own-real canonical dataset, KIC FK/engine evidence, system
  runtime.
- **UNKNOWN:** 14-D bimanual 1119/1123-50/1124-100.
- No training config or checkpoint using 1127-20 was found.

No DTC file was edited; the correction is recorded separately.

---

## 7. Canonical kinematic contract

Candidate local v1:

- `jcheng-learning/src/jcheng_learning/kinematics/contract.py`
- `src/jcheng_learning/schemas/kinematic-state.v1.schema.json`
- golden fixture and 6 contract tests
- `jcheng-learning/docs/KIC-CANONICAL-KINEMATIC-CONTRACT.md`

It separates joint identity/order/units, sign/offset, limit layers, calibration
and model revisions, frame, provenance, gripper quantities and frame/TCP
semantics. It is not a published cross-repo contract until interfaces review.

Limit layers are kept separate: manufacturer, firmware, recorder, URDF,
simulator, operational, physically verified. The J4 −5° offset is not part of
any production layer.

---

## 8. Calibration engine

`jcheng-simulation/.../kic_calibration.py` and
`scripts/kic_calibration_synthetic.py`.

Model: `q_model = S * q_raw + b`; `T_tcp = T_base_delta * FK(q_model) * T_flange_tcp`.

Synthetic results:

| Case | Rank | Condition | Max error |
|---|---:|---:|---:|
| identifiable fixed base | 9 | 45.9 | 4.9e−4 |
| base/TCP full orientation | 12 | 74.5 | 6.6e−4 |
| base/TCP fixed pose | 6 | 6.1e15 | 0.127 |
| outlier robust (3/32) | 9 | 50.2 | 3.4e−4 |
| poor excitation | 6 | 3.6e4 | 0.024 |
| sign search | — | — | positive mask wins |

The solver is synthetic-only. No candidate was written to a model or
controller. The gauge case is deliberately preserved as a failure example.

---

## 9. Identifiability

`docs/KIC-IDENTIFIABILITY-REPORT.md`

- 16 / 64 sign masks plausible under firmware + base; J2/J3 positive, J1/J4/J5/J6
  not unique.
- 26 zero-offset alternatives plausible; J4 −5° counterexample not adopted.
- Historical 6×6 Jacobian rank 6 at 300 states.
- Position-only base/TCP rank 3 at fixed orientation (stacked diverse poses can reach 6); fixed-pose synthetic rank 6 with condition
  6.1e15; full-orientation synthetic rank 12 with condition 74.
- TCP candidate separations: 7.5 mm, 36.0 mm, 43.5 mm; orientation-only cannot
  distinguish them.
- A 1° zero-offset sensitivity gives 20.6 mm p95 TCP displacement; 0.25° gives
  5.1 mm.

Signs, zeros, base and TCP remain **NOT_IDENTIFIABLE** from available data.

---

## 10. Uncertainty

`evidence/20261208_kic_g11/uncertainty.json`

| Declared joint σ | TCP p95 | TCP max |
|---|---:|---:|
| 0.25° | 5.1 mm | 9.5 mm |
| 0.5° | 10.3 mm | 24.7 mm |
| 1.0° | 20.6 mm | 40.6 mm |
| 2.0° | 41.2 mm | 89.4 mm |

These are declared sensitivity ranges, not calibrated probability models.
They show why an uncalibrated zero map cannot support sub-millimetre claims.

---

## 11. Ablations and failures

| ID | Experiment | Result |
|---|---|---|
| KIC-A01 | normalized vs degree vs radian | normalized dominates; degree/radian fail limits/base |
| KIC-A02 | rounding/quantization residual | 94 explained by dedup; 0 mapping residual |
| KIC-A03 | sign search | 16 plausible; J2/J3 constrained |
| KIC-A04 | zero-offset identifiability | 26 plausible; not identifiable |
| KIC-A05 | TCP discrimination | orientation-only rank 4; position-only rank 8 |
| KIC-A06 | synthetic calibration recovery | 9-parameter recovery passes; gauge cases fail correctly |
| KIC-A07 | observation noise | 0.25–2° sensitivity table |
| KIC-A08 | observation quantity/diversity | 6/20/50 pose protocols; joint σ 0.0228/0.00248/0.00047 rad, TCP σ 3.91/0.493/0.090 mm |
| KIC-A09 | degenerate configurations | fixed pose rank 6; no false calibration |
| KIC-A10 | cross-engine runtime | SDFormat PASS; Gazebo arbitrary state BLOCKED |
| KIC-A11 | gripper command-to-gap | model gap = command; physical gap unresolved |
| KIC-A12 | uncertainty propagation | 20.6 mm p95 at 1° |
| KIC-A13 | historical impact revalidation | release cluster revalidated; values corrected |
| KIC-A14 | cross-robot adapter portability | contract/logic generic; only PiPER X exercised |

Failures are retained, not averaged away.

---

## 12. G2 observation readiness

`docs/KIC-G2-INDEPENDENT-OBSERVATION-PROTOCOL.md`

- Minimal: 6 poses, rank 9, 0.0228 rad joint σ / 3.91 mm TCP σ — screening only.
- Standard: 20 poses, 0.5 mm/2 mrad, 0.00248 rad joint σ / 0.493 mm TCP σ —
  minimum bounded study.
- High-confidence: 50 poses, 0.2 mm/1 mrad, 0.00047 rad joint σ / 0.090 mm TCP σ.
- Position-only rank 8; orientation-only rank 4; full 6D pose is mandatory.

Protocol readiness **PASS**; physical K2 remains **BLOCKED**.

---

## 13. GSH / OCM / DTC dependencies

- `docs/KIC-G1.1-TO-GSH-HANDOFF.md` — static FK evidence, X-002 boundary,
  candidate calibration is synthetic-only.
- `docs/KIC-G1.1-TO-OCM-HANDOFF.md` — frames, observation protocol, K2 blocked.
- `docs/KIC-G1.1-TO-DTC-HANDOFF.md` — corrected units, release cluster, lineage.

X-002 remains a GSH contact/dynamics question. KIC did not declare an engine
correct.

---

## 14. Benchmark and regression

`jcheng-benchmark/evidence/benchmark_20261208_kic_g11/`

| Suite | Level | Samples | Result |
|---|---|---:|---|
| `kic-calibration-behavior-v1` | L1 mock | 6 | PASS |
| `kic-historical-lineage-v1` | L4 recorded | 94 | PASS |
| G1 `kic-kinematic-consistency-v1` | L1 mock | 5,344 | PASS (G1) |
| G1 `kic-historical-reconstruction-v1` | L4 recorded | 20 | PASS (G1) |

The calibration suite tests correct behavior, not physical accuracy. The
lineage suite tests attribution, not independent samples.

---

## 15. Repository changes, PRs, CI

| PR | Base | Head | State |
|---|---|---|---|
| simulation #26 | G1 #24 | see PR head | open, CI pending |
| learning #73 | G1 #72 | `378acd6` | open, CI pending |
| benchmark #25 | G1 #23 | `0bf01cb` | open, CI pending |
| research #56 | G1 #54 | `ebab56d` | open, CI pending |
| ops #67 | main | `7e822e3` | open, CI pending |

The four G1.1 PRs are **stacked**: they must not merge before their G1 base.
No post-merge regression is claimed because none is merged.

---

## 16. Limitations

- 1127-20 mapping is INFERRED; no recorder manifest/calibration.
- No independent pose, physical TCP, gripper gap or force data.
- No physical joint sign/zero verification.
- Gazebo arbitrary-state runtime unavailable; only SDFormat conversion and
  zero-state runtime were verified.
- Synthetic calibration and observation results are not physical evidence.
- 14-D bimanual datasets are not audited.
- `own-real` `truth_source=bus_read` is not independent; measurements are a copy
  of state.
- No post-merge regression.

---

## 17. Remaining blockers and G2 admission

**Blockers:** K2 independent pose, K3 command semantics, physical calibration,
Gazebo arbitrary-state setter, hardware authorization/safety review.

**G2 admission requires:** recorder manifest/calibration, ≥20 independent 6D
poses (standard protocol), ≥5 held-out poses, measured TCP, measured gripper
gap/direction, safe authorized pose set, separate hardware safety review.

---

## Final status

| Item | Status |
|---|---|
| G1.1 EVIDENCE CLOSURE | **PASS** |
| G2 OFFLINE READINESS | **PARTIAL** |
| K1 HISTORICAL RECONSTRUCTION | **PASS** |
| K2 INDEPENDENT HISTORICAL POSE | **BLOCKED** |
| K3 RECORDED-COMMAND DYNAMICS | **BLOCKED** |
| PHYSICAL KINEMATIC CALIBRATION | **NO** |
| GENERALIZED INFRASTRUCTURE | **VERIFIED SCOPE: PiPER X + synthetic adapter logic** |
| POST-MERGE REGRESSION | **NOT RUN** |
| REAL-ROBOT SAFETY VERIFIED | **NO** |
| FUNCTIONAL SAFETY CERTIFIED | **NO** |
| DEPLOYMENT READY | **NO** |
