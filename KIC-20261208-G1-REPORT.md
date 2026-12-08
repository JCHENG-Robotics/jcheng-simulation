# KIC-20261208-G1 — Kinematic Identity & Calibration Report

**Task:** KIC-20261208-G1 · PiPER X historical-data semantics, canonical joint
identity, robot-description integrity, independent FK, cross-engine kinematic
consistency, historical reconstruction, identifiability and evidence gates.

**Status:** K1 reconstruction **PASS** · MuJoCo consistency **PASS** · Gazebo
conversion **PASS** · Gazebo arbitrary-state runtime **BLOCKED** · physical
calibration **NOT VERIFIED** · K2/K3 **BLOCKED**.

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

Nothing in this task opened a device, CAN interface, serial port or a robot
DDS domain. Gazebo ran in an isolated `GZ_PARTITION` with gravity disabled for
the zero-state read and was killed by its own PID. Raw datasets are unchanged.

---

## A. Executive summary

The DTC-CRM conclusion that the `1127-20` arm columns are degrees is **not
supported**. The columns are the PiPER recorder's `RANGE_M100_100` normalized
values. Mapping them through the recorder's `MotorCalibration` gives a
physically plausible trajectory:

- 9,600 / 9,600 frames inside the recorder/firmware envelope;
- 0 frames below the base plane;
- link6 z from **0.148 m to 0.448 m**;
- reference FK vs MuJoCo K1 over 28,800 link samples: max **4.32e−7 m** and
  **8.37e−7 rad**.

The raw-as-degrees hypothesis gives 3,287 firmware joint-frame violations and
1,352 below-base frames in the same sample; raw-as-radians is worse. The
32-sign search in DTC-CRM was searching around the wrong unit hypothesis.

What is solved:

- reference recorder mapping is documented and numerically verified;
- `1127-20` is canonically reconstructed to K1 under an explicitly **inferred**
  target mapping;
- the pinned URDF tree, axes, limits and fixed frames are audited;
- independent FK exists and is tested;
- URDF vs MuJoCo and URDF vs Gazebo SDFormat are numerically consistent;
- the gripper model is separated from physical gap, command stroke and the
  ambiguous 103.08 mm value;
- benchmark suites and K1 evidence are runnable and consumed.

What is not solved:

- `1127-20` has no recorder manifest; the target mapping is inferred;
- joint signs are not unique (16 plausible combinations under limits + base
  plane);
- zero offsets are not identifiable (26 plausible alternatives);
- TCP and base-to-cell frames are not independently measured;
- no independent historical pose exists (K2 BLOCKED);
- command semantics/control mode are unconfirmed (K3 BLOCKED);
- the physical gripper closed gap and 103.08 mm definition are unresolved;
- Gazebo arbitrary-state runtime equivalence is unavailable in this build;
- X-002 contact disagreement remains with GSH and is not a static FK issue.

The DTC-CRM sim-to-real **K1** block is lifted. K2/K3 remain blocked for
independent reasons, not because of a unit error.

---

## B. Dataset semantic audit

### B.1 Inventory

| Dataset | Format | Episodes / frames | Role | Provenance | Status |
|---|---|---|---:|---|---|
| `piper_20261129_085556_train` | LeRobot v3 | 51 / 26,127 | reference recorder | `manifest.json` names source `/home/ckw/.../piper_20261129_085556` | VERIFIED mapping reference |
| `own-real-piper_x-20261129-000004` | `jcheng.dataset.v1` | 51 / 25,541 | canonical check | native provenance, calibration, bus-read claim | canonical reference |
| `1127-20` | LeRobot v3 | 20 / 9,600 | target historical | no recorder manifest next to the dataset | INFERRED mapping |
| `1127`, `1127-merged-local`, `piper_20261127_*` | LeRobot v3 | not audited in this pass | historical variants | external drive | NOT PROCESSED |

The target `1127-20` data fingerprint is
`sha256:9d28574ba57ea12c5abe6709c73914288460e4e6bcf9580cccff7b29bf33bdee`
over data/metadata; media is excluded and that boundary is recorded.

### B.2 Field semantics

| Field | Recorder meaning | Status |
|---|---|---|
| `observation.state[0:6]` | six arm joints normalized `-100..100` | INFERRED for 1127-20; VERIFIED for reference |
| `observation.state[6]` | gripper normalized `0..100` over 0.0995 m | INFERRED direction for 1127-20 |
| `action[0:6]` | recorded command candidate | not equal to state; no control-mode proof |
| `action[6]` | gripper command candidate | direction follows the state channel |
| `timestamp` | per-episode relative seconds; resets each episode | VERIFIED |
| `frame_index` | 0..N−1 per episode | VERIFIED |
| `episode_index` | contiguous 0..19 | VERIFIED |

The `1127-20` gripper starts/ends at raw ≈0.2 and plateaus at 93–99 during
grasp. The own-real dataset starts/ends near 0 and opens positive. The two
datasets therefore use opposite gripper directions; the target uses an
inverted gripper profile. This is a dataset-specific inference, not a global
PiPER X convention.

### B.3 Recorder provenance

The reference raw dataset has a manifest; `1127-20` does not. The documented mapping reproduces 26,033 / 26,127 raw frames (99.64%) at
five-decimal rounding, and the first frame exactly, against the canonical
native dataset. The residual is consistent with the documented 586-frame image
dedup and floating-point rounding; this is a record-level check, not physical
validation. Applying the same arithmetic
to `1127-20` is supported by the identical schema, `robot_type`, feature names
and 30 fps, but is **not** proof that the same calibration was used. It remains
`INFERRED`.

---

## C. Canonical mapping registry

Machine-readable evidence:

- `jcheng-learning/src/jcheng_learning/lerobot/piper_semantics.py`
- `jcheng-learning/evidence/20261208_kic/1127-20.audit.json`
- `jcheng-learning/evidence/20261208_kic/1127-20-reconstruction/manifest.json`

| Mapping | Source unit | Arm transform | Gripper | Status |
|---|---|---|---|---|
| `piper_m100_100_calibrated_v1` | normalized `-100..100` | calibration degrees → rad | `0..100` → `0..0.0995 m` | DOCUMENTED |
| `piper_m100_100_calibrated_inverted_gripper_v1` | same | same | inverted | INFERRED for 1127-20 |
| `raw_degrees_hypothesis` | degree | `radians(raw)` | mm → m | negative control |
| `raw_radians_hypothesis` | radian | identity | mm → m | negative control |

Calibration ranges (recorder, not URDF): J1 ±150°, J2 0…180°, J3 −170…0°,
J4 ±100°, J5 ±65°, J6 −100…130°. The model/firmware gaps are recorded in §G.

---

## D. Joint identity

| Item | Result |
|---|---|
| Names/order | `joint1..joint6`, `gripper`; explicit field names |
| URDF axes | all six `0 0 1` in the joint frame |
| Positive direction | not independently observed; source convention positive |
| Zero reference | not independently observed |
| Unit | reference mapping VERIFIED; target INFERRED |
| Joint limits | URDF and firmware differ; see §G |

The recorder mapping uses signs all `+1`, offsets all `0`. The data cannot
uniquely confirm this:

- **16 / 64** sign combinations stay inside the firmware envelope and above
  the base plane. J2 and J3 must be positive; J1/J4/J5/J6 can be flipped.
- The sign set is `NOT_IDENTIFIABLE_FROM_AVAILABLE_DATA`.
- No per-episode or global offset was fitted.

---

## E. Identifiability

`jcheng-simulation/evidence/20261208_kic/identifiability.json`

- 6×6 geometric Jacobian of `link6`: rank 6 at all 300 sampled states;
  min singular value median 0.162, max 1.214. No kinematic rank deficiency.
- 16 plausible sign candidates (firmware + base plane).
- 26 plausible single-joint zero-offset alternatives at ±1°/±5°.
- A J4 −5° offset would remove the 63 URDF-limit violations. It is recorded as
  a **model-limit-fitting counterexample** and is **not adopted**.
- TCP and base frames are not identifiable without an independent pose.
- Verdict: `PARAMETER IDENTIFIABILITY ASSESSED = YES`; signs and zeros remain
  unknown.

Required to resolve: recorder manifest/calibration, one independent pose, a
known reference posture, a gripper direction observation, and a measured TCP.

---

## F. Gripper identity

`jcheng-simulation/evidence/20261208_kic/gripper_identity.json`

| Quantity | Value / status |
|---|---|
| Model master travel | 0…0.1 m |
| Model opening definition | finger-origin separation = master command; closed 0 |
| MJCF equality | ±0.5, opposite axes, same convention |
| Historical `1127-20` raw | 0.201…99.296 |
| Historical canonical opening | 0.0007…0.0993 m (inverted direction) |
| System profile physical-gap claim | closed 25.4 mm / open 126.53 mm; NOT independently verified |
| Measured caliper stroke | 103.08 mm; definition AMBIGUOUS |
| Measured pad face | 55.25 × 20.85 mm |
| Model pad boxes | 54 × 20 mm combined per pair |
| Physical calibration | NOT VERIFIED |

The model uses a zero closed-gap convention. A raw command or model `q` cannot
be equated to a physical gap while the 25.4 mm claim is unresolved. The
103.08 mm value is not the URDF limit and was not used to widen it.

---

## G. URDF integrity

`jcheng-simulation/evidence/20261208_kic/urdf_integrity.json`

The chain is a 12-joint tree (6 revolute, master gripper, 2 mimic, 3 fixed
frames). All parsed origin rotations are orthonormal with determinant +1.

| Joint | Parent → child | Origin xyz | Origin rpy | Axis | Limits (rad) |
|---|---|---|---|---|---|
| joint1 | base_link → link1 | 0 0 0.123 | 0 0 π | 0 0 1 | ±2.6179938 |
| joint2 | link1 → link2 | 0 0 0 | −π/2, −3.005806, −π | 0 0 1 | 0…3.1415926 |
| joint3 | link2 → link3 | 0.28503 0 0 | 0 0 2.8380798 | 0 0 1 | −2.9670597…0 |
| joint4 | link3 → link4 | 0.27364 0 0 | 0 0 0.0806342 | 0 0 1 | ±1.553343 |
| joint5 | link4 → link5 | 0.07466 0 0 | −π/2, π/2, 0 | 0 0 1 | ±1.553343 |
| joint6 | link5 → link6 | 0 −0.035 0 | π/2, 0, 0 | 0 0 1 | ±2.9670597 |

Recorded source disagreements:

- **MJCF limits** differ on all six joints (J1 ±2.688, J2 0…3.403, J3
  −3.054…0, J4/J5 ±1.571, J6 ±2.880). The MJCF is a checked-in artifact with
  no generator in the tree.
- **Simulation/system profile** narrows J6 to ±2.880 rad.
- **Learning profile** widens J4/J5 and narrows J6 (J4 ±100°, J5 ±65°,
  J6 ±120°).
- **`joint_map.yaml` gripper axes** declared `[1,0,0]` while the xacro has
  `0 0 1` / `0 0 -1`. This was a real documentation defect and was corrected in
  this task; a regression test now compares the map to the xacro.
- `joint_map.yaml` TCP is `0 0 0` and marked unmeasured; the system uses a
  150 mm cell tool; the legacy replay uses 0.1065 m; the AGX example uses
  0.1425 m. No single TCP is physical truth.

Verdict: **structural integrity verified**; physical geometry and TCP are not.

---

## H. Reference FK

`jcheng-simulation/ros2_ws/src/jcheng_simulation_robots/jcheng_simulation_robots/kic_kinematics.py`

- ROS-free, engine-free URDF parser and FK; no runtime import.
- Parses arm URDF + gripper xacro; resolves mimic joints; returns every link
  pose.
- Deterministic configurations: zero, midpoint, home candidate, single-joint
  ±, near-lower/near-upper, combination branches, DTC joint6 = 0 and −π/2,
  and gripper openings 0/25/50/75/100 mm.
- Tests cover RPY convention, a simple chain, mimic, pose errors, the pinned
  model and the joint-map axes.

`jcheng-simulation/evidence/20261208_kic/reference_fk.json` contains 34
configurations. Independent FK is **READY**.

---

## I. Cross-engine consistency

### I.1 MuJoCo

`jcheng-simulation/evidence/20261208_kic/mujoco_consistency.json`

- MuJoCo 3.3.7, `mj_forward`, direct `qpos`; 334 configurations, 2,672 link
  samples.
- max translation **4.743e−7 m**; max orientation **8.886e−7 rad**.
- mean 2.04e−7 m / 6.27e−7 rad; p95 4.28e−7 m / 8.87e−7 rad.
- Verdict **PASS** at the pre-registered 1e−4 thresholds.

### I.2 Gazebo SDFormat conversion

`jcheng-simulation/evidence/20261208_kic/gazebo_consistency.json`

- Real `gz sdf -p` conversion of the pinned xacro (after the plant's 1 g
  placeholder inertial normalization); 334 configurations.
- max translation **1.82e−10 m**; max orientation **4.71e−8 rad**.
- Verdict **PASS**.

### I.3 Gazebo runtime

`jcheng-simulation/evidence/20261208_kic/gazebo_runtime_zero.json`

- Real `gz sim` process, unique partition, gravity disabled; one
  `/world/kic/pose/info` message at zero.
- 8 links; max translation **1.75e−10 m**; max orientation **2.98e−8 rad**.
- Verdict **PASS for zero only**.
- Arbitrary static joint states are **BLOCKED**: this Gazebo build exposes no
  static joint setter. Gazebo also logs that Bullet Featherstone does not
  create the mimic constraints.

X-002 interpretation: the fixed-base kinematic chains agree. The engine
disagreement is not a static FK difference; contact geometry/parameters,
mimic handling and dynamics are the remaining candidates for GSH.

---

## J. Historical reconstruction

`jcheng-learning/evidence/20261208_kic/1127-20-reconstruction/` and
`jcheng-simulation/evidence/20261208_kic/historical_fk.json`

| Item | Result |
|---|---|
| Episodes | 20 / 20 |
| Frames | 9,600 / 9,600 |
| Mapping applicability | INFERRED |
| Frames valid under firmware envelope | 9,600 |
| Frames below base plane | 0 |
| Frames beyond URDF limits | 63 (J4; model narrower than recorder) |
| link6 z range | 0.14776…0.44826 m |
| Gripper opening range | 0.0007…0.0993 m |
| K1 samples | 28,800 |
| K1 max translation / orientation | 4.32e−7 m / 8.37e−7 rad |
| K1 verdict | PASS |

Per-episode metrics are in `historical_fk.json`; the raw-to-canonical arrays are
in the reconstruction `.npz`/`.json.gz`. No episode was deleted or clipped.

---

## K. Sim-to-real comparison levels

| Level | Status | Reason |
|---|---|---|
| K1 — replay reconstruction consistency | **PASS** | canonical data, reference FK and MuJoCo agree; 9,600 frames valid |
| K2 — independent historical pose validation | **BLOCKED** | no independent historical end-effector/object pose; no verified camera extrinsic + time sync for 1127-20 |
| K3 — recorded command dynamic comparison | **BLOCKED** | control mode, action timing and session initial state unconfirmed; replaying measured states is not command reproduction |

The K1 pass is a data/conversion consistency result. It does not prove the
recorded state is a physical truth or that the target mapping is the recorder's
original mapping.

---

## L. Ablation

`jcheng-simulation/evidence/20261208_kic/ablation.json` (1-in-5 sample)

| Group | Firmware joint-frame violations | Frames below base | link6 z min/max |
|---|---:|---:|---:|
| K0 raw radians | 9,173 / 11,520 | 685 / 1,920 | −0.522 / 0.753 m |
| K1 normalized arm | **0** | **0** | **0.148 / 0.448 m** |
| K1b raw degrees | 3,287 / 11,520 | 1,352 / 1,920 | −0.233 / 0.172 m |
| K3 all-positive | 0 | 0 | 0.148 / 0.448 m |
| K3 J4 flip | 0 | 0 | 0.152 / 0.639 m |
| K4 J4 −5° counterexample | 0 | 0 | 0.147 / 0.456 m |
| K5 flange TCP | 0 | 0 | 0.148 / 0.448 m |
| K5 150 mm tool TCP | 0 | 0 | 0.0005 / 0.377 m |

Ordering is not applicable: field names are explicit. The gripper normal and
inverted mappings differ only in direction (0.0002…0.0988 vs
0.0007…0.0993 m). Frame choice shifts the path but no independent observation
selects it.

Conclusion: unit interpretation is the dominant factor; signs, offsets and TCP
remain non-identifiable; a model-limit-fitting offset is not adopted.

---

## M. Benchmark

`jcheng-benchmark/evidence/benchmark_20261208_kic/`

| Suite | Level | Samples | Result |
|---|---|---:|---|
| `kic-kinematic-consistency-v1` | L1 mock | 5,344 | PASS (3/3 thresholds) |
| `kic-historical-reconstruction-v1` | L4 recorded | 20 | PASS (6/6 thresholds) |

The engine suite max translation is 4.743e−7 m and max orientation 8.886e−7 rad.
The historical suite min valid ratio is 1.0, max below-base/firmware violations
0, K1 max 4.315e−7 m / 8.374e−7 rad. `urdf_violation_frames_max` is recorded as
34 and is deliberately **not** thresholded; it is a model-limit discrepancy.

---

## N. GSH / OCM handoff

- `docs/KIC-TO-GSH-HANDOFF.md` — arm mapping, gripper quantities, frames, X-002
  kinematic findings and permitted experimental use.
- `docs/KIC-TO-OCM-HANDOFF.md` — canonical frames, transform convention,
  historical semantics, uncertainty and required observations.

Both handoffs state that physical calibration, TCP and object pose are not
verified. No handoff grants motion authority.

---

## O. Repository status matrix

| Repository | Initial SHA | Final SHA | KIC branch | Worktree | PR | CI/gate | Merge status | Post-merge |
|---|---|---|---|---|---|---|---|---|
| `jcheng-simulation` | `cd3eceb` | see PR head | `kic/g1-kinematic-identity-20261208` | `.worktrees/kic-g1-sim` | [#24](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/24) | local pytest/gate pass; CI in progress after numpy test dependency | not merged | not run |
| `jcheng-learning` | `b1fe0b5` | `92755d7` | same | `.worktrees/kic-g1-learning` | [#72](https://github.com/JCHENG-Robotics/jcheng-learning/pull/72) | local pytest/gate pass; CI in progress | not merged | not run |
| `jcheng-benchmark` | `9dabf14` | `49a3a93` | same | `.worktrees/kic-g1-bench` | [#23](https://github.com/JCHENG-Robotics/jcheng-benchmark/pull/23) | local pytest/gate pass; CI pass | not merged | not run |
| `jcheng-research` | `c17936f` | `600a664` | same | `.worktrees/kic-g1-research` | [#54](https://github.com/JCHENG-Robotics/jcheng-research/pull/54) | research-gate pass | not merged | not run |
| `jcheng-ops` | `45eb691` | `2907083` | same | `.worktrees/kic-g1-ops` | [#65](https://github.com/JCHENG-Robotics/jcheng-ops/pull/65) | ops/quality gates pass | not merged | not run |
| `jcheng-system` | `3bcc22e` | not modified | — | — | — | — | — |
| `jcheng-interfaces` | `496e2f1` local | not modified | — | — | — | — | — |
| `jcheng-devices` | dirty user checkout | not modified | — | — | — | — | — |

DTC-CRM #23 and Research #53 remain unmerged and were not modified. The KIC
worktrees were created from `origin/main`; no GSH/DTC branch was reset or
overwritten.

---

## P. Reproducibility

All commands are offline. Use the KIC worktrees, not the primary checkouts.

```bash
# 1. Reference FK and URDF audit
cd jcheng-simulation/.worktrees/kic-g1-sim
export JCHENG_ASSET_ROOT=$HOME/.local/share/jcheng/assets
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_reference_fk.py --out evidence/20261208_kic/reference_fk.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_urdf_audit.py --sdf /tmp/kic_gazebo/piper_x.sdf \
  --out evidence/20261208_kic/urdf_integrity.json

# 2. MuJoCo
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  $HOME/.venvs/gsh-mujoco/bin/python scripts/kic_mujoco_consistency.py \
  --out evidence/20261208_kic/mujoco_consistency.json

# 3. Gazebo conversion + zero-state runtime
set +u; source /opt/ros/jazzy/setup.bash
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots:$PYTHONPATH \
  python3 scripts/kic_gazebo_consistency.py \
  --out evidence/20261208_kic/gazebo_consistency.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots:$PYTHONPATH \
  python3 scripts/kic_gazebo_runtime_zero.py --sdf /tmp/kic_gazebo/piper_x.sdf \
  --out evidence/20261208_kic/gazebo_runtime_zero.json

# 4. Dataset audit and reconstruction
cd jcheng-learning/.worktrees/kic-g1-learning
PYTHONPATH=src python3 scripts/kic_piper_dataset_audit.py \
  --dataset /path/to/1127-20 --out evidence/20261208_kic/1127-20.audit.json \
  --applicability INFERRED
PYTHONPATH=src python3 scripts/kic_reconstruct_piper.py \
  --dataset /path/to/1127-20 \
  --out-dir evidence/20261208_kic/1127-20-reconstruction \
  --mapping piper_m100_100_calibrated_inverted_gripper_v1 \
  --applicability INFERRED

# 5. Historical FK/K1, identifiability, ablation, gripper
cd ../../jcheng-simulation/.worktrees/kic-g1-sim
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  $HOME/.venvs/gsh-mujoco/bin/python scripts/kic_historical_fk.py \
  --reconstruction /path/to/1127-20-reconstruction \
  --out evidence/20261208_kic/historical_fk.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_identifiability.py \
  --reconstruction /path/to/1127-20-reconstruction \
  --out evidence/20261208_kic/identifiability.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_ablation.py --audit /path/to/1127-20.audit.json \
  --out evidence/20261208_kic/ablation.json

# 6. Benchmark
cd jcheng-benchmark/.worktrees/kic-g1-bench
python3 scripts/kic_export_samples.py --mujoco-json ... --gazebo-json ... \
  --historical-json ... --out-dir /tmp/kic-benchmark
PYTHONPATH=src python3 -m jcheng_benchmark.cli run \
  --spec benchmarks/suites/kic-kinematic-consistency-v1.yaml \
  --data /tmp/kic-benchmark/engine-consistency.jsonl \
  --operator zcode-kic --host "$(hostname)" \
  --json evidence/benchmark_20261208_kic/engine-consistency.json
PYTHONPATH=src python3 -m jcheng_benchmark.cli run \
  --spec benchmarks/suites/kic-historical-reconstruction-v1.yaml \
  --data /tmp/kic-benchmark/historical-reconstruction.jsonl \
  --operator zcode-kic --host "$(hostname)" \
  --json evidence/benchmark_20261208_kic/historical-reconstruction.json
```

Evidence integrity: `evidence/20261208_kic/SHA256SUMS` in both simulation and
learning. Source datasets are outside git and are fingerprinted in the JSON.

---

## Q. Future physical calibration requirements

1. Recorder manifest/version and `MotorCalibration` for `1127-20`.
2. Per-joint physical zero reference and positive direction.
3. Physical gripper closed gap and pad-to-pad opening; definition of the
   103.08 mm measurement.
4. TCP calibration and base-to-cell transform.
5. One independent end-effector/object pose with a known frame and clock.
6. Camera/extrinsic calibration valid for the historical session.
7. A Gazebo arbitrary-static-state setter or a dedicated plugin.
8. Independent physical safety verification.

These are requirements and a plan only; no real robot operation is included.

---

## Mandatory acceptance gates

| Gate | Status | Note |
|---|---|---|
| 0 Offline safety | PASS | no device, CAN, serial or robot domain |
| 1 Repository isolation | PASS | KIC worktrees from `origin/main`; other branches untouched |
| 2 Raw data integrity | PASS | read-only; fingerprints recorded |
| 3 Dataset provenance | PARTIAL | reference verified; 1127-20 has no recorder manifest |
| 4 Unit mapping | PARTIAL | reference VERIFIED; target INFERRED |
| 5 Joint identity | PARTIAL | names/order documented; signs/zeros not identifiable |
| 6 Gripper identity | PARTIAL | model mapping yes; physical calibration no |
| 7 URDF integrity | PASS | structural, with source disagreements recorded |
| 8 Reference FK | PASS | independent, tested, 34 configurations |
| 9 MuJoCo consistency | PASS | max 4.74e−7 m / 8.89e−7 rad |
| 10 Gazebo consistency | PARTIAL | SDF conversion + zero runtime PASS; arbitrary state BLOCKED |
| 11 Historical reconstruction | PASS | 20/20 episodes, 9,600/9,600 frames, K1 |
| 12 Independent pose validation | BLOCKED | no independent pose |
| 13 Dynamic trajectory validation | BLOCKED | command semantics unconfirmed |
| 14 Identifiability | PASS | 64 sign candidates, 26 offsets, rank 6; uncertainties recorded |
| 15 Calibration integrity | PASS | no fitting; protocol frozen before confirmatory runs |
| 16 Benchmark integration | PASS | two suites consumed and passed |
| 17 Research integrity | PASS | claims limited to evidence; negative results kept |
| 18 Concurrent task governance | PASS | DTC/GSH/OCM branches not modified |
| 19 Evidence reproducibility | PASS | SHAs, fingerprints, commands recorded |
| 20 Repository governance | PASS | no self-approval, no branch protection bypass |

---

## Final capability assessment

| Capability | Status | Boundary |
|---|---|---|
| HISTORICAL DATA PROVENANCE READY | PARTIAL | reference verified; 1127-20 inferred |
| DATASET UNIT SEMANTICS VERIFIED | PARTIAL | reference yes; target inferred |
| JOINT ORDERING VERIFIED | PARTIAL | explicit named fields; physical order not independently observed |
| JOINT SIGN VERIFIED | NO | 16 plausible candidates |
| JOINT ZERO REFERENCE VERIFIED | NO | 26 plausible offsets |
| CANONICAL JOINT MAPPING READY | PARTIAL | versioned profiles; target inferred |
| GRIPPER MODEL MAPPING VERIFIED | YES | model gap = command; no physical claim |
| PHYSICAL GRIPPER CALIBRATION VERIFIED | NO | no closed-gap/pad measurement |
| URDF STRUCTURAL INTEGRITY VERIFIED | YES | 12-joint tree, axes, limits, frames |
| URDF PHYSICAL GEOMETRY VERIFIED | NO | external model; no metrology |
| TCP FRAME VERIFIED | NO | 0.1425/0.15/0.1065/centroid candidates |
| REFERENCE FK READY | YES | independent, tested |
| MUJOCO KINEMATIC CONSISTENCY VERIFIED | YES | shared-geometry consistency |
| GAZEBO KINEMATIC CONSISTENCY VERIFIED | PARTIAL | conversion + zero runtime; arbitrary state blocked |
| CROSS-ENGINE GRIPPER CONSISTENCY VERIFIED | PARTIAL | model convention agrees; physical gap unresolved |
| CROSS-ENGINE DYNAMIC CONSISTENCY VERIFIED | NO | not tested |
| HISTORICAL RECONSTRUCTION READY | YES | K1, 1127-20 inferred mapping |
| INDEPENDENT PHYSICAL POSE VALIDATION READY | NO | K2 blocked |
| SIM-TO-REAL K1 RECONSTRUCTION VERIFIED | YES | 4.32e−7 m / 8.37e−7 rad |
| SIM-TO-REAL K2 INDEPENDENT POSE VERIFIED | BLOCKED | no independent observation |
| SIM-TO-REAL K3 DYNAMIC COMPARISON VERIFIED | BLOCKED | command semantics unconfirmed |
| PARAMETER IDENTIFIABILITY ASSESSED | YES | signs/offsets/TCP recorded |
| KINEMATIC BENCHMARK READY | YES | two suites |
| GSH HANDOFF READY | YES | with physical limits stated |
| OCM HANDOFF READY | YES | with frame uncertainty stated |
| POST-MERGE REGRESSION VERIFIED | NO | PRs not merged |
| REAL-ROBOT SAFETY VERIFIED | NO | no real robot |
| FUNCTIONAL SAFETY CERTIFIED | NO | no certification |
| DEPLOYMENT READY | NO | offline research only |

---

## Stop conditions

KIC stops here rather than expanding scope:

- the historical semantic audit is complete for `1127-20` and the reference;
- the unit error is identified and corrected under an explicit profile;
- sign/zero/TCP non-identifiability is recorded with required observations;
- the gripper quantities are separated and the physical gap remains open;
- URDF structural defects are audited and the joint-map axis defect is fixed;
- an independent FK and two engine consistency checks are runnable;
- historical K1 is restored and benchmarked;
- GSH/OCM handoffs exist;
- X-002 is handed to GSH with a static-FK exclusion.

Not started: KIC Generation-2, real hardware calibration, large URDF rebuild,
dynamics optimization, new simulator, RL training, deployment.

---

## Safety statement

This task did not command, enable, reset or stop a real robot. It did not open
CAN, serial, GPIO or a device network. Gazebo was isolated and PID-owned.
Simulation joint states were set only for kinematic diagnostics and are not
physical controller tracking.

`REAL-ROBOT SAFETY VERIFIED = NO`

`FUNCTIONAL SAFETY CERTIFIED = NO`

`DEPLOYMENT READY = NO`
