# KIC G1.2 — bimanual kinematic identity report

Task: `TASK-KIC-20261208-G12-G2R1`

Datasets: `1119`, `1123-50`, `1124-100` (14-D `bi_piper_follower`)  
Frame: per-arm `link6`; relative pose uses the model-default identity base
transform and is **not** a physical inter-arm calibration.

## 1. Column identity

All three datasets declare:

```
left_joint1..6.pos, left_gripper.pos,
right_joint1..6.pos, right_gripper.pos
```

The left/right order is documented by names. It is not independently verified
that the physical left arm is the first block. The data also have a shared
14-D row per timestamp, which proves software co-registration, not hardware
clock synchronization.

## 2. Per-arm FK

The G1 normalized PiPER mapping was applied independently to each 7-D block.
Results (1/10 stride):

| Dataset | Left activity (max joint σ) | Right activity | Left violations | Right violations |
|---|---:|---:|---:|---:|
| `1119` | 45.45 | 35.88 | 0 | 0 |
| `1123-50` | 38.06 | 0.012 | 0 | 0 |
| `1124-100` | 40.14 | 17.02 | 0 | 0 |

- `1119`: both arms active.
- `1123-50`: right arm is effectively inactive; the 14-D vector still has a
  right block, but it must not be treated as an active second arm.
- `1124-100`: right arm is partially active.
- All arm blocks stay inside the recorder/firmware envelope under the inferred
  mapping.

This is **per-arm FK INFERRED**, not independent two-arm calibration.

## 3. Relative pose under model-default bases

Using `T_right = inv(T_left_link6) @ T_right_link6` with both bases at the
model origin (identity relative base transform):

| Dataset | Relative x range | Relative y range | Relative z range | Max relative orientation |
|---|---:|---:|---:|---:|
| `1119` | −0.334…0.265 m | −0.409…0.450 m | −0.430…0.371 m | 2.386 rad |
| `1123-50` | −0.193…0.283 m | −0.068…0.335 m | −0.164…0.187 m | 2.531 rad |
| `1124-100` | −0.246…0.294 m | −0.073…0.438 m | −0.276…0.273 m | 2.464 rad |

These large ranges are expected for two independently mounted arms; they are
**not** evidence of a physical base separation or a common world frame. No
inter-arm extrinsic measurement exists.

Applying +10 mm along X and +1° about Z to the right base in the
model-default left-base frame changes the per-frame relative wrist poses.
The mean translation change is 10.55, 10.23 and 9.90 mm for the three
datasets in table order. The maximum changes are 13.83, 10.23 and 10.14 mm.
Rotation changes by 1° in each case.

## 4. Ablations

### Left/right swap

Swapping the two 7-D blocks changes the per-arm wrist positions by:

| Dataset | Mean displacement | Max displacement |
|---|---:|---:|
| `1119` | 0.188 m | 0.484 m |
| `1123-50` | 0.201 m | 0.348 m |
| `1124-100` | 0.201 m | 0.457 m |

The swap is clearly distinguishable numerically, but no independent physical
observation selects which block is left. The identity remains **AMBIGUOUS**.

### Joint ordering

Names are explicit and unique; no permutation was applied. A row-order
permutation would be a data-semantic error, not a calibration candidate.

### Sign convention

The normalized mapping uses positive signs for both arms. No independent sign
observation exists; per-arm sign identity remains **UNKNOWN**, as in G1.

### Synchronization

The 14-D row is simultaneous by construction. There is no independent
inter-arm hardware clock or transport-delay evidence. Synchronization quality
is **UNKNOWN**.

### Handover semantics

No handover labels or independent object transfer observations exist.
Handover event semantics are **UNKNOWN**.

## 5. Availability matrix

| Capability | Status | Reason |
|---|---|---|
| Per-arm FK | INFERRED | normalized mapping inferred; no per-arm physical calibration |
| Joint ordering | DOCUMENTED | explicit names |
| Left/right identity | AMBIGUOUS | no independent identity evidence |
| Inter-arm extrinsic | UNKNOWN | no measured base-to-base transform |
| Shared world frame | NOT VERIFIED | no common external reference |
| Synchronization | UNKNOWN | shared row is not a clock proof |
| Handover semantics | UNKNOWN | no labels |
| Relative pose uncertainty | DECLARED RANGE | perturbation/sensitivity only |
| Bimanual canonical reconstruction | PARTIAL | per-arm states, no verified relative frame |

## 6. Verdict

- Separate per-arm reconstruction is possible and is internally consistent.
- Physical bimanual relative pose is **NOT VERIFIED**.
- The model-default identity base transform must never be quoted as a real
  inter-arm extrinsic.
- `1123-50` is single-arm-dominant; `1124-100` is partially two-arm; `1119` is
  the only clearly two-active-arm set.
- K2 independent observation remains BLOCKED.
