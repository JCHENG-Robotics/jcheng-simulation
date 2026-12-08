# KIC G1.2 — integration, lineage and G2 readiness report

**Task:** `TASK-KIC-20261208-G12-G2R1`

**Predecessors:** KIC G1, KIC G1.1/G2R  
**Status:** G1.2 evidence closure **PASS** · G2 offline readiness **PARTIAL** ·
K1 **PASS** · K2 **BLOCKED** · K3 **BLOCKED** · physical calibration **NO**.

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
PHYSICAL CALIBRATION           = NO
DEPLOYMENT READY               = NO
```

No device, CAN, serial or robot DDS domain was opened. Raw data and G1/G1.1
evidence were not overwritten.

---

## 1. Executive summary

G1.2 closed the remaining offline evidence questions that could be closed and
kept the physical/bimanual blockers explicit:

- **Image-level lineage verification succeeded**: the importer's duplicate-image
  rule was reproduced on the actual videos. 26,127 raw frames → 25,541 kept,
  586 dropped, 492 duplicate-state and 94 unique-state drops; all 51 native
  episode counts and state sequences match exactly; sampled PNG pixel hashes
  match raw decoded frames.
- **Static states are exact, timing is not**: native re-timing compresses the
  timeline by 19.53 s total (max 0.93 s per episode). Five unique-state drops
  occur during gripper motion. This is a temporal training-data bias, not a
  mapping defect.
- **Full dataset audit**: 10 datasets inventoried; 1 raw mapping verified, 1
  canonical SI representation, 8 inferred/unknown. `1127-20` still lacks a
  recorder manifest/calibration.
- **Bimanual 14-D audit**: per-arm FK is plausible with zero firmware-limit
  violations, but left/right identity is ambiguous, `1123-50` right arm is
  inactive, and no inter-arm extrinsic exists. Relative pose is not physical.
- **Solver hardening**: separated joint-radian and TCP-metre errors, covariance
  coverage, multi-start, robust loss, held-out residual and gauge failures.
- **Independent observation recovery**: no admissible K2 pose exists; K2 stays
  BLOCKED. The 150 mm TCP is a physical candidate, not independent K2 evidence.
- **Gazebo runtime**: still reproducibly BLOCKED (no joint setter/topic; mimic
  unsupported).
- **Studio**: stable read-only diagnostic CLI/API is ready; no production Studio
  code was changed.
- **Cross-robot portability**: contract/FK tested with a synthetic mixed-DOF
  model and the real Gate-2 2-DOF model when `xacro` is available.

---

## 2. Actual repository state

`docs/KIC-G1.2-INTEGRATION-STATUS.md`

| Repository | G1 | G1.1 | Current KIC state |
|---|---|---|---|
| simulation | #24 **merged to main** (`3d328cd`) | #26 merged before #24 | main has G1+G1.1 |
| learning | #72 merged | #73 open, head `98aa55b`, CI success | G1.1 awaiting review |
| benchmark | #23 merged | #25 merged | main has G1+G1.1 |
| research | #54 open, head `cfc52713` | #56 open, head `8a8bb5a`, stacked | neither merged |
| ops | #65 merged | #67 merged | main has both |

No self-approval, branch-protection bypass or unauthorized merge was done.
G1.2 branches are based on the current G1/G1.1 heads, not on stale main.

Post-merge regression:

| Repository | Result |
|---|---|
| learning main (G1 only) | 403 passed / 11 skipped; gate OK |
| benchmark main (G1+G1.1) | pytest/gate OK |
| ops main (G1+G1.1) | 9 tests/gate OK |
| simulation main (G1+G1.1) | 151 passed / 2 skipped; gate OK |
| research G1/G1.1 | NOT RUN (not merged) |

---

## 3. G1/G1.1 findings — confirmed, corrected, superseded

| Finding | G1.2 result |
|---|---|
| 1127-20 normalized arm mapping | CONFIRMED |
| 26,033/26,127 five-decimal matches | **CORRECTED**: the 94 are unique-state dedup drops; native sequence is exact |
| DTC degree/mm claim | SUPERSEDED |
| DTC release cluster | REVALIDATED in physical degrees |
| K1 | PASS |
| K2/K3 | BLOCKED |
| Gazebo SDFormat conversion | PASS (conversion only) |
| Gazebo runtime | BLOCKED |
| Signs/zero offsets/TCP | NOT IDENTIFIABLE |
| Bimanual relative pose | NOT VERIFIED |

The later owner KIC fixes (`fd51826`, `e2bbc6b`) were included before G1.2
analysis; no stale solver result is reused.

---

## 4. Historical lineage finalization

`jcheng-learning/evidence/20261208_kic_g12/image_dedup_audit.json`

| Quantity | Value |
|---|---:|
| Raw frames | 26,127 |
| Kept native frames | 25,541 |
| Dropped | 586 |
| Dropped, duplicate state | 492 |
| Dropped, unique state | 94 |
| Native episodes with matching kept count | 51 / 51 |
| Episodes with matching state sequence | 51 / 51 |
| Sample top-camera PNG-vs-raw image hashes | 51 / 51 |
| Duplicate camera counts | top 381, left wrist 242 |
| Unique drops during gripper motion | 5 |
| Total native timeline compression | 19.533 s |
| Max per-episode compression | 0.933 s |
| Unique-drop state jump p95 / max | 1.69e−2 / 3.61e−2 |
| Baseline one-frame step median | 1.446e−2 |

The norm over all seven coordinates gives a unique-drop p95 of 0.01694, above
the one-frame baseline median of 0.01446. The norm mixes radians and metres
and is descriptive. Kept states match in order. Re-timing compresses the native
timeline, and five unique-state drops occur during gripper motion.

The exact image hashes for dropped events and sampled native PNGs are in the
audit JSON. The script can regenerate all video hashes.

---

## 5. Historical impact

`docs/KIC-HISTORICAL-IMPACT-REPORT.md` (G1.1) remains valid. G1.2 adds:

- the image-level confirmation of the dedup lineage;
- the temporal compression and 5 gripper-motion drops as explicit learning
  caveats;
- the recovered external 7-axis/16-DOF converter project is **not** PiPER X
  provenance (different robot type, 25 fps) and was rejected;
- no DTC file was edited.

---

## 6. Canonical contract changes

The candidate contract from G1.1 is unchanged in v1. G1.2 adds:

- a mixed-DOF/mixed-joint-type portability test (revolute + prismatic);
- a second-robot Gate-2 test when `xacro` is available;
- a read-only diagnostic view that consumes the contract evidence.

The contract remains repository-local until interfaces review; it is not a
published cross-repo standard.

---

## 7. Calibration solver validation

`docs/KIC-CALIBRATION-SOLVER-VALIDATION.md`

Per-unit audit over 10 synthetic trials (2e−4 m / 2e−4 rad noise):

| Parameter | Mean abs | Max abs | P95 abs |
|---|---:|---:|---:|
| Joint zero offset (rad) | 2.85e−4 | 1.48e−3 | 9.89e−4 |
| TCP offset (m) | 9.43e−5 | 2.79e−4 | 2.04e−4 |

The old mixed `4.9e−4` is not a metre error. Covariance coverage: 0.778 /
0.989 / 1.000 at 1/2/3σ (90 samples). Multi-start spread: 2.62e−6 rad /
3.67e−7 m. Huber beats linear under 5/32 outliers. Held-out: 0.402 mm /
0.373 mrad RMSE. Fixed-pose base/TCP remains rank 6 with condition 6.1e15;
full orientation rank 12 with condition 74.5.

---

## 8. Identifiability and uncertainty

- 16 sign masks, 26 zero-offset alternatives.
- Historical stacked position-only base/TCP rank **11** over 200 poses; a
  single fixed orientation is rank 3. Synthetic full 6D orientation rank 12.
- TCP separations 7.5 / 36.0 / 43.5 mm; orientation-only cannot distinguish.
- 1° zero-offset TCP p95 20.6 mm; 0.25° 5.1 mm.
- Observation protocol: minimal joint σ 0.0228 rad / TCP σ 3.91 mm; standard
  0.0025 rad / 0.496 mm; high 0.000475 rad / 0.0914 mm.
- Position-only rank 8; orientation-only rank 4; full 6D is mandatory.

---

## 9. Ablations and failures

| ID | Experiment | Result |
|---|---|---|
| KIC-A01 | normalized vs degree vs radian | normalized; other hypotheses fail limits/base |
| KIC-A02 | image dedup / rounding | image-level 586/94 reproduced; 0 native mismatch |
| KIC-A03 | sign search | 16 plausible; J2/J3 constrained |
| KIC-A04 | zero offsets | 26 plausible; not identifiable |
| KIC-A05 | TCP discrimination | 7.5 mm closest pair; orientation-only rank 4 |
| KIC-A06 | synthetic calibration | identifiable recovery; gauge/outlier tests |
| KIC-A07 | observation noise | 0.25–2° sensitivity; coverage audit |
| KIC-A08 | observation quantity/diversity | 6/20/50 protocols; joint/TCP sigmas separated |
| KIC-A09 | degenerate configurations | fixed pose rank 6; poor excitation rank 6 |
| KIC-A10 | Gazebo runtime | BLOCKED, no joint setter |
| KIC-A11 | gripper command-to-gap | model gap = command; physical gap unknown |
| KIC-A12 | uncertainty propagation | 20.6 mm p95 at 1° |
| KIC-A13 | historical impact | image-level lineage; DTC cluster revalidated |
| KIC-A14 | cross-robot portability | synthetic mixed-DOF + Gate-2 local test |

Failures are retained; no failed bound was relaxed.

---

## 10. Bimanual identity

`docs/KIC-BIMANUAL-IDENTITY-REPORT.md`

- `1119`: both arms active; `1123-50`: right arm inactive; `1124-100`: right
  arm partially active.
- Per-arm FK: zero limit violations under inferred mapping.
- Left/right identity: AMBIGUOUS; swap changes model-frame wrist positions by
  0.188–0.201 m on average across the three datasets.
- Inter-arm extrinsic: UNKNOWN; relative pose under model-default bases spans
  up to ~0.45 m / 2.5 rad and is not physical.
- Synchronization: shared 14-D row only; hardware sync unknown.
- Handover semantics: UNKNOWN.
- Bimanual canonical reconstruction: PARTIAL; relative pose NOT VERIFIED.

---

## 11. Independent observation recovery

`docs/KIC-INDEPENDENT-EVIDENCE-RECOVERY.md`

Available calibrations (cell/top/wrist/TCP 150 mm, working plane, tray pose)
are session-specific or object-only and do not provide a synchronized
independent 6D end-effector pose for 1127-20. The 150 mm TCP is a physical
candidate but not independent K2 evidence.

**K2 remains BLOCKED.** K2 protocol readiness remains PASS.

---

## 12. Gazebo runtime

`evidence/20261208_kic_g12/gazebo_runtime_blocker.json`

- Gazebo 8.15.0; no joint setter service or joint command topic.
- `/world/kic/set_pose` request type `gz.msgs.Pose`, not joint state.
- Bullet Featherstone does not create mimic constraints.
- Arbitrary-state runtime **BLOCKED**; SDFormat conversion is not runtime.

MuJoCo remains the primary kinematic research engine.

---

## 13. Studio diagnostics

`docs/KIC-STUDIO-INTEGRATION-STATUS.md`

- `scripts/kic_diagnose.py` + `kic_diagnostics.py` provide a stable read-only
  CLI/API, no Agent required.
- It reports dataset fingerprint/representation/mapping confidence/model
  revision/limits/FK/engine evidence/TCP candidates/uncertainty/blocked items.
- It always reports `physical_calibration=NO` and fail-closed missing evidence.
- No Studio production motion code, device path or DDS access was added.
- Studio product integration is pending review.

---

## 14. Cross-robot portability

- Contract supports mixed revolute/prismatic joints with per-joint units.
- Synthetic 2-DOF+prismatic adapter test passes.
- Real Gate-2 2-DOF model test runs when `xacro` is available; skipped
  otherwise.
- This is **synthetic/adapter scope**, not a claim of support for a second
  physical robot.

---

## 15. Benchmark and regression

`jcheng-benchmark/evidence/benchmark_20261208_kic_g12/`

| Suite | Level | Samples | Result |
|---|---|---:|---|
| `kic-image-lineage-v1` | L4 recorded | 586 | PASS |
| `kic-calibration-validation-v1` | L1 mock | 7 | PASS |
| G1/G1.1 suites (regression) | L1/L4 | 5,344 + 20 + 6 + 94 | PASS |

Post-merge regression is PASS for simulation main (G1+G1.1), learning main (G1),
benchmark main and ops main; NOT RUN for unmerged research KIC and the open
learning G1.1 PR.

| G1.2 PR | Base | Head |
|---|---|---|
| simulation #28 | main | see PR head |
| learning #74 | G1.1 #73 | `6d59a80` |
| benchmark #26 | main | `a6f8e32` |
| research #57 | G1.1 #56 | `9aba880` |
| ops #68 | main | `bdeef5e` |

---

## 16. Remainders, limitations, blockers

**Limitations:** synthetic solver evidence; no physical calibration; no
independent 6D pose; bimanual extrinsic/synchronization unknown; 1127-20
recorder manifest missing; temporal dedup compression; Gazebo runtime blocked;
no Studio UI integration; no post-merge regression for unmerged KIC PRs.

**Blockers:** K2 independent pose, K3 command semantics, physical calibration,
Gazebo joint setter, hardware authorization/safety review, bimanual extrinsic.

---

## 17. G2 admission criteria

1. `1127-20` recorder manifest/`MotorCalibration`/hardware identity.
2. Standard observation set: 20 independent 6D poses, 0.5 mm / 2 mrad, ≥5
   held-out poses.
3. Measured TCP, base/tool extrinsic, gripper closed/open gap and direction.
4. Safe authorized pose set and separate hardware safety review.
5. Frozen calibration/validation protocol.
6. For bimanual: independent inter-arm extrinsic and synchronization evidence.

---

## Final status

| Item | Status |
|---|---|
| G1/G1.1 INTEGRATION STATUS | **PARTIAL** |
| POST-MERGE REGRESSION | **PASS for merged simulation/learning/benchmark/ops; NOT RUN for research/open G1.1** |
| HISTORICAL DATASET VERIFICATION COVERAGE | **10/10 inventoried; 1 raw mapping verified; 8 inferred/unknown** |
| HISTORICAL LINEAGE VERIFICATION | **PASS (image-level)** |
| BIMANUAL CANONICAL RECONSTRUCTION | **PARTIAL** |
| BIMANUAL EXTRINSIC VERIFICATION | **NOT VERIFIED / UNKNOWN** |
| CALIBRATION SOLVER ROBUSTNESS | **PASS (synthetic scope)** |
| INDEPENDENT OBSERVATION RECOVERY | **BLOCKED** |
| GAZEBO RUNTIME VERIFICATION | **BLOCKED** |
| STUDIO DIAGNOSTIC INTEGRATION | **PARTIAL (CLI/API ready; UI pending)** |
| CROSS-ROBOT PORTABILITY | **PARTIAL (synthetic + local Gate-2 check)** |
| K1 | **PASS** |
| K2 | **BLOCKED** |
| K3 | **BLOCKED** |
| G2 OFFLINE READINESS | **PARTIAL** |
| PHYSICAL CALIBRATION | **NO** |
| REAL-ROBOT SAFETY VERIFIED | **NO** |
| FUNCTIONAL SAFETY CERTIFIED | **NO** |
| DEPLOYMENT READY | **NO** |
