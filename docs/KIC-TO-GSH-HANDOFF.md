# KIC → GSH handoff (KIC-20261208-G1)

Status: **offline kinematic evidence complete for K1; physical calibration is
not verified.** This note does not authorize real-robot motion and does not
transfer motion authority.

## 1. Confirmed/limited arm mapping

| Item | Status | Value |
|---|---|---|
| Canonical names/order | DOCUMENTED | `joint1`, `joint2`, `joint3`, `joint4`, `joint5`, `joint6`, `gripper` |
| Reference raw recorder mapping | VERIFIED for the reference dataset | raw `RANGE_M100_100` → `MotorCalibration` degrees → radians; gripper `0..100` → `0.0995 m` |
| `1127-20` arm mapping | INFERRED | same normalized mapping; no recorder manifest |
| `1127-20` gripper direction | INFERRED | raw low = open, raw high = closed; inverted relative to own-real |
| Joint signs | NOT IDENTIFIABLE from data alone | J2/J3 must be POSITIVE under limits+base; J1/J4/J5/J6 have 16 plausible combinations total |
| Zero offsets | NOT IDENTIFIABLE | 26 plausible ±1°/±5° single-joint alternatives |
| URDF axes | VERIFIED from pinned xacro | all six joints `0 0 1` in the joint frame |
| URDF limits | VERIFIED from pinned xacro | J1 ±2.6179938, J2 0…3.1415926, J3 −2.9670597…0, J4/J5 ±1.553343, J6 ±2.9670597 |
| Firmware/recorder envelope | DOCUMENTED | J1 ±150°, J2 0…180°, J3 −170…0°, J4 ±100°, J5 ±65°, J6 −100…130° |
| Model/firmware limit gap | OPEN | J4/J5/J6 differ; do not widen a model to fit data |

Canonical mapping formula:
`q_rad = signs * radians(calibration_lower + (raw + 100)/200 * (calibration_upper - calibration_lower)) + offsets`.
The reference dataset uses signs all `+1` and offsets all `0`; `1127-20`
inherits them as an inference, not a measurement.

## 2. Gripper identities that must not be collapsed

- `model_gap = master gripper command` for the pinned URDF/MJCF (closed 0,
  open 0.1 m); finger origins separate by exactly the command.
- `1127-20` canonical opening under the inverted mapping: 0.0007…0.0993 m.
- The system profile comment claims a physical gap of 25.4…126.53 mm; this is
  **not measured by KIC**, and it does not match the zero-closed-gap model.
- The 103.08 mm caliper value is **AMBIGUOUS** (inner gap, outer width,
  one-finger travel or another definition). Do not treat it as the URDF limit.
- Model contact boxes cover 54 × 20 mm per pad pair; the measured pad face is
  55.25 × 20.85 mm. Contact pressure is not calibrated.

GSH may use the model gap as a model quantity. GSH must not label it a
physical opening or use it to set a real gripper limit.

## 3. Frames and TCP

| Frame | Definition | Status |
|---|---|---|
| `base_link` | URDF root; `world_to_base_link` fixed identity | structural |
| `link6` | wrist output | verified structurally |
| `flange_link` | fixed child of `link6`, origin 0 0 0 | verified structurally |
| `gripper_base` | `flange_link` + 0.0045 m z, yaw +90° | verified structurally |
| `gripper_link1/2` | finger bodies at `gripper_base + 0.138 m z` | verified structurally |
| TCP | 0.1425 m finger-body origin candidate, 0.15 m measured cell tool candidate, 0.1065 m legacy candidate | **UNMEASURED / not unique** |

Do not assume a TCP offset from the standard Piper example (0.1425 m) is the
PiPER X physical fingertip. The 150 mm system tool is a per-cell asset, not a
URDF value.

## 4. X-002 kinematic findings

- URDF vs MuJoCo: PASS at 334 configurations, max 4.74e−7 m / 8.89e−7 rad.
- URDF vs Gazebo/SDFormat conversion: PASS at 334 configurations, max
  1.82e−10 m / 4.71e−8 rad.
- Gazebo runtime zero state: PASS for 8 links.
- Gazebo arbitrary-state runtime: BLOCKED; no static joint setter.
- The engines share the same upstream geometry. Their X-002 disagreement is
  therefore **not explained by a static FK difference**. Remaining candidates
  are contact geometry (mesh vs boxes), contact parameters, mimic handling and
  dynamics. Hand those to GSH; KIC does not declare an engine correct.

## 5. Permitted experimental use

- Use the pinned URDF/MJCF and the reported opening convention for model-side
  experiments.
- Label any gripper result `MODEL-CONDITIONAL` while the closed gap is unresolved.
- Do not use `1127-20` as a physical ground truth for contact force, grasp
  success or gripper opening.
- Do not modify the shared URDF/MJCF to make a contact result pass; open a
  separate variant with provenance.

## 6. Remaining unknowns

1. Physical zero reference and positive direction for all six joints.
2. Physical closed-gap offset and pad-to-pad opening.
3. Definition of the 103.08 mm caliper value.
4. TCP and base-to-cell transform.
5. Recorder manifest/version for `1127-20`.
6. A Gazebo arbitrary-state setter or plugin for runtime equivalence.
