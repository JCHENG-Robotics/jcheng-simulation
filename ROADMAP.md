# jcheng-simulation roadmap

> Status: **v0.2.0 release candidate** as of 2026-12-06, pin `jcheng-interfaces` v0.3.0. A
> multi-robot catalog and a single plant engine run offline on Jazzy/Harmonic:
> `armpi_ultra` and `gate2_arm` on both backends, and `piper_x` from an external
> MIT description (mock verified, Gazebo partially verified). CI pins the Jazzy
> image and Python 3.12 (2026-11-28). The absorbed PiPER X MuJoCo replay / RL /
> DSRL pipeline runs offline and now reproduces the 64/101 picked / 68/101
> placed 1124-100 result from the repository tree with one flag
> (`--scene-variant analysis`, 128×86×44 mm box / 28.5 mm pads); the checked-in
> 124×82×45 baseline full-101 rate is still not measured. The
> mobile base, the second gripper finger, the external camera model and the
> contract revision are not started.

## PiPER X simulation evidence (2026-12-08)

[KIC G1.2](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/28) adds offline image lineage, a bimanual audit and diagnostics. [GSH seating study](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/43) records simulated seating improvement in the pinned MuJoCo fixture. The separate [OCM C5 geometry audit](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/44) still rejects C5 for its frozen air-approach cases. [Isaac Sim diagnosis](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/22) remains blocked after a clean installation. Reproduce the engine-specific contact findings independently and retain the separate OCM clearance gate. Physical calibration, contact validation and Isaac Sim remain open.

## DTC simulation evidence (2026-12-07)

The [DTC report](docs/DTC-20261206-G1-REPORT.md) records measured-geometry models, offline contact experiments and RTX 5090 MuJoCo renders. Isaac Sim startup remains blocked. The Gazebo/Bullet and MuJoCo 2 mm offset seating outcomes disagree. Contact-model transfer and physical acceptance remain open.

## Current state

| Item | State | Evidence |
|---|---|---|
| Contract, boundary and domain-43 skeleton | Complete (2026-11-26); pin `jcheng-interfaces` v0.3.0 (2026-11-29) | `capability.yaml`; `tests/` |
| Jazzy image pin and Python 3.12 CI | Complete (2026-11-28) | `.github/workflows/ci.yml`; CHANGELOG |
| Robot catalog and generic engine (`jcheng.simulation_robot.v1`) | Complete (2026-11-26) | `ros2_ws/src/jcheng_simulation_robots/`; `docs/MULTI_ROBOT.md` |
| `armpi_ultra` deterministic mock plant | Complete (2026-11-26) | engine run; `evidence/20261126_multi_robot_engine/` |
| `armpi_ultra` Gazebo plant, lidar, camera, gripper | Complete, offline (2026-11-26) | same evidence |
| `gate2_arm` Gazebo plant and controller profiles | Complete, offline (2026-11-26) | same evidence |
| `piper_x` profile from the external MIT description | Partially verified (2026-11-26) | `docs/robots/piper_x/`; evidence §12 |
| PiPER X MuJoCo replay / RL / DSRL pipeline (`rjx`, `wyt`, `dsrl_real`, `rl_grasp`) | Complete, offline (2026-12-03): replay default arms from `observation.state`, gripper from `action`; assets outside git | `pipelines/piper_x_mujoco/`; `pipelines/piper_x_mujoco/README.md` |
| PiPER X MuJoCo analysis-scene full-101 reproduction | Verified, offline (2026-12-05): `--scene-variant analysis` materialises the 128×86×44 / 28.5 mm scene under `runs/<out>/scene_analysis` and compiles it; 64 picked / 68 placed / 0 dropped / 0 errors, per-episode equality with the 2026-12-03 run | `pipelines/piper_x_mujoco/wyt/tools/replay_kit.py`; `pipelines/piper_x_mujoco/README.md` |
| PiPER X MuJoCo baseline-scene full-101 rate | Unverified (2026-12-05): checked-in 124×82×45 / 25 mm scene only ep0 1/1; do not quote 64/101 for it | `pipelines/piper_x_mujoco/README.md` |
| PiPER X MuJoCo upstream asset provenance | Open (2026-12-03): `rjx`/`wyt` MuJoCo copy of a colleague tree; `agx_arm_sim` excluded (no LICENSE); permission to confirm | `pipelines/piper_x_mujoco/README.md` |
| External-asset profiles (`requires_env`, `asset_prefix`) | Complete (2026-11-26) | engine tests; piper_x |
| Fail-closed startup chain (every Gazebo plant) | Complete, offline (2026-11-26) | same evidence |
| Compatibility entry points (`sim.launch.py`, `gazebo.launch.py`) | Deprecated but working (2026-11-26) | `ros2_ws/src/jcheng_simulation_{bringup,arm}/launch/` |
| Second gripper finger (`l_joint` mimic) | Not started | Single right finger in `armpi_ultra` |
| External/wrist camera calibration model | Not started | Nominal camera mount only |
| Mobile base (wheels, LiDAR mount, Nav2) | Not started | Fixed-base models only |
| Scenario integration with `jcheng_testkit` | Planned | No cross-repo scenario yet |
| `capability-manifest.v1` revision for offline/domain 43 | Planned (the tagged v0.3.0 schema still requires domain 42 and a lease) | Documented deviation only |

## Milestones

| Milestone | Scope | State | Exit criterion | Evidence |
|---|---|---|---|---|
| M0 | Contract-compliant SIM skeleton | Complete (2026-11-26) | Contract, boundary and domain tests pass | `tests/` |
| M1 | Deterministic mock plant | Complete (2026-11-26) | Joint setpoints move within limits; synthetic scan publishes | engine run in evidence |
| M2 | Gazebo Harmonic fixed-base arm | Complete, offline (2026-11-26) | World loads; controllers active; JTC goal reaches the target | `evidence/20261126_multi_robot_engine/` |
| M2b | Migrated 2-DoF arm plant | Complete, offline (2026-11-26) | Build, xacro/SDF, fail-closed startup and a JTC goal pass on domain 43 | same evidence |
| M2c | Multi-robot catalog + generic engine | Complete, offline (2026-11-26) | Three profiles, one launch, one gate, both backends | `docs/MULTI_ROBOT.md`; ADR 0003 |
| M3 | Contract revision for offline plants | Planned | `jcheng-interfaces` schema accepts `class: offline` with domain 43; all pins updated | — |
| M4 | Model fidelity and full gripper | Planned | Both fingers, measured link geometry and camera extrinsics documented | — |
| M5 | Scenario integration | Planned | `jcheng_testkit` drives a plant on domain 43 and records an L3 report | — |
| M6 | Mobile base plant | Planned | Diff-drive base, LiDAR mount and Nav2 input validated offline | — |
| M7 | External-asset device in the catalog | Complete, partially verified (2026-11-26) | A device whose URDF/meshes live under `$JCHENG_ASSET_ROOT` loads and runs | `docs/robots/piper_x/`; evidence §12 |

## Next

1. **M3 — contract revision.** Propose a `capability-manifest` revision in
   `jcheng-interfaces` that permits `safety.class: offline`,
   `requires_lease: false` and a simulation-only domain 43. The v0.3.0 tag does
   not include it. Until then this repository keeps the documented local
   exception; do not change the values without the contract tag and hash update.
2. **M7 follow-up — Piper X fidelity.** Characterise and tune tracking under
   gravity (the default gain 10 + damping 1.0 leaves up to ~0.04 rad error and
   some oscillation), resolve the headless collision-mesh warnings, and decide
   how to represent the mimic fingers without physics-engine support.
3. **M4 — model fidelity.** Add the `l_joint` mimic to `armpi_ultra`, replace
   the provisional link lengths with a documented read-only comparison against
   the vendor description, and add an external camera model. Do not copy vendor
   meshes into this repository.
4. **Retire the compatibility wrappers.** Once recorded commands and evidence
   no longer reference `jcheng_simulation_bringup/sim.launch.py` and
   `jcheng_simulation_arm/gazebo.launch.py`, delete the two thin packages so the
   engine is the only entry point.

## Out of scope

- Real hardware access of any kind: serial, CAN, GPIO, video devices, bus
  servos, motor bridge, e-stop.
- Runtime motion authority, leases, deadman, safety state machine and the
  vendor DDS domain; those stay in `jcheng-system`.
- MoveIt planning, perception algorithms and Nav2 policy; this repository only
  supplies a plant and sensor models.
- Vendor meshes, vendor source, model weights and recorded hardware data.
- One package or launch per device; the catalog is the extension point.
- Any claim that mock or Gazebo results validate the robot.

## Dependencies

- `jcheng-interfaces` `>=0.3,<0.4`, contract hash
  `sha256:8bc92d18a503ec54db443596eec232b5117f4c6d510f7493d4e107b93a5d3358`
  (adopted 2026-11-29). The tagged v0.3.0 schema still requires domain 42 and a
  lease, so this repository keeps its documented local exception.
- `jcheng-system` API `>=0.1,<0.2` for future scenario integration; no runtime
  dependency in v0.1.
- Gazebo Harmonic and ROS 2 Jazzy on the simulation host. Robot-bound work
  remains Humble and requires separate operator authorization.
