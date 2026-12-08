# KIC → OCM handoff (KIC-20261208-G1)

Status: **offline frames and conventions only.** No object pose is verified.
This note grants no motion authority and does not certify a grasp reference.

## 1. Canonical frames

All transforms use the URDF/REP-103 convention: right-handed, metres, radians,
`T_parent_child` maps a child-frame point into the parent frame, and
`T = [R p; 0 1]`. URDF `origin rpy` is fixed-axis roll/pitch/yaw
(`Rz(yaw) @ Ry(pitch) @ Rx(roll)`).

| Frame | Parent | Transform | Status |
|---|---|---|---|
| `base_link` | `world` | identity via fixed `world_to_base_link` | structural |
| `link1` | `base_link` | `(0,0,0.123)`, yaw π | structural |
| `link2` | `link1` | identity origin, rpy `(-π/2, -3.005806, -π)` | structural |
| `link3` | `link2` | `(0.28503,0,0)`, yaw 2.8380798 | structural |
| `link4` | `link3` | `(0.27364,0,0)`, yaw 0.0806342 | structural |
| `link5` | `link4` | `(0.07466,0,0)`, rpy `(-π/2, π/2, 0)` | structural |
| `link6` | `link5` | `(0,-0.035,0)`, roll π/2 | structural |
| `flange_link` | `link6` | identity | structural |
| `gripper_base` | `flange_link` | `(0,0,0.0045)`, yaw π/2 | structural |
| `gripper_link1/2` | `gripper_base` | `(0,0,0.138)`, rpy (π/2,0,0) / (π/2,0,−π) | structural |
| TCP | `link6` / flange | 0.1425 / 0.15 / 0.1065 m candidates | **UNMEASURED** |
| object grasp reference | — | none | **UNKNOWN** |

## 2. Canonical joint state

- Order: `joint1..joint6`, then `gripper`.
- Units: rad, rad, rad, rad, rad, rad, m.
- The reference recorder mapping is documented; `1127-20` is inferred.
- Historical states are measured candidates, not independently verified pose
  truth.
- `1127-20` gripper uses the inverted direction (low raw = open). Do not reuse
  the own-real gripper direction for it.
- 63 historical frames exceed the URDF J4 limit but remain inside the
  firmware envelope. A consumer must decide whether to reject, clamp or flag
  them; silent clipping is not allowed.

## 3. Historical trajectory semantics

- `1127-20`: 20 episodes / 9,600 frames, 30 fps, per-episode relative
  timestamps. All frames are K1-valid. Reference FK vs MuJoCo max
  4.32e−7 m / 8.37e−7 rad.
- K1 is reconstruction consistency only. It does not provide object pose,
  camera extrinsics, force, contact or task success.
- K2/K3 are BLOCKED. There is no independent historical pose observation and
  no confirmed command/replay semantics.
- The DTC-CRM “degrees/mm” and “unphysical under all signs” conclusions are not
  supported; the normalized recorder mapping resolves the unit error.

## 4. Transform uncertainty

| Item | Uncertainty | Consequence |
|---|---|---|
| Base-to-cell | not re-derived here; system/perception records are partial | do not use `1127-20` for cell-frame object poses |
| TCP | multiple candidates, none measured | object pose relative to flange cannot be converted to a unique TCP pose |
| Camera extrinsic | not audited for `1127-20` | no independent K2 pose |
| Time sync | per-episode relative timestamps; no cross-stream clock proof | do not align object observations without a clock-domain record |
| Gripper opening | model gap vs physical gap unresolved | in-hand object width cannot be inferred from the command |

## 5. What OCM may use

- The structural joint chain and canonical joint names/order for model-side
  object-centric experiments.
- The K1-reconstructed `1127-20` trajectories as a motion/state reference,
  labelled `K1 RECONSTRUCTION ONLY`.
- The gripper model opening as a model quantity, labelled
  `MODEL-CONDITIONAL`.

OCM must not:

- treat the reconstructed flange/TCP pose as an observed object pose;
- assume the model gripper gap equals the physical gap;
- use `1127-20` as evidence of a successful tray insertion or object grasp;
- apply a new zero offset or TCP to make an object pose look plausible.

## 6. Required future observations

1. A recorder manifest/version and calibration for `1127-20`.
2. One independent end-effector or object pose with a known frame and clock.
3. A measured TCP and base-to-cell transform.
4. A physical gripper gap measurement at closed and open.
5. A camera/extrinsic calibration valid for the historical session.
