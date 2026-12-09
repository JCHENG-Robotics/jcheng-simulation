# Changelog

All notable changes to this project are documented here. Format based on
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/); this project follows
[Semantic Versioning](https://semver.org/).

## [Unreleased]

- **2026-12-08.** [KIC G1.2](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/28) adds offline image lineage, a bimanual audit and diagnostics. [GSH seating study](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/43) records simulated seating improvement in the pinned MuJoCo fixture. The separate [OCM C5 geometry audit](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/44) still rejects C5 for its frozen air-approach cases. [Isaac Sim diagnosis](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/22) remains blocked after a clean installation.

- The [DTC report](docs/DTC-20261206-G1-REPORT.md) records measured-geometry models, offline contact experiments and RTX 5090 MuJoCo renders. Isaac Sim startup remains blocked.

- DTC measured parameters (2026-12-07, offline): user-provided caliper values
  for finger stroke/pads, tray geometry/mass and insertion slot are recorded as
  MEASURED with provenance. A tray model generated from them settles on the
  ground with the measured 69 g (`PASS_TRAY_GEOMETRY_CONTACT`). Grasp, placement
  and insertion remain unverified; five clarifications and the camera/table
  measurements are still required.

- OCU Closure L2 (2026-12-06, offline): a real headless Gazebo 8.15.0/dartsim run
  loads `piper_x_lab.sdf`, activates the controllers, executes a bounded joint
  trajectory and records measured joint motion; a missing world fails closed.
  Adds `scripts/l2_gazebo_evidence.py`, evidence and integrity tests. Fixes a
  false startup failure caused by a flag the watchdog could not observe. The
  dartsim build cannot construct the mesh collisions, so contact/grasp is NOT
  verified and no task-level claim is made.

### Added

- OCU Generation-1 offline execution ladder (2026-12-06): a ROS-free
  `jcheng_simulation_robots.offline` package with L0 mock, L1 URDF-kinematic and
  L3 replay backends, a refused L4 hardware stub, a provenance-hashed lab-cell
  scene, seeded perturbations, a deterministic pick/insert task, a headless
  smoke CLI and `jcheng.simulation.execution_record.v1`. Adds the
  `ocu_lab_cell.sdf` primitive cell (table, tray, top-opening shelf slot, fixed
  side camera) for the existing `world:=` override. No device or DDS path.
  See `docs/OFFLINE_EXECUTION.md` and `evidence/20261206_ocu_offline/`.
- One-flag reproduction of the 1124-100 analysis scene (2026-12-05):
  `replay_kit.py --scene-variant analysis` copies the checked-in scene and
  parts under `runs/<out>/scene_analysis`, applies only the 128×86×44 mm box
  and the +1.75 mm pad collider shift (closed gap 25 → 28.5 mm), and compiles
  the copy. A full 101-episode replay from the repository tree then matches the
  2026-12-03 run: 64 picked / 68 placed / 0 dropped / 0 errors, per-episode
  equality on status, pick/place, t_c/t_g, lift, contact frames and pad
  distances. `results.json` records `scene_variant`, `scene_variant_spec`,
  `scene_file` and the generated scene/part hashes. The checked-in baseline
  scene's full-101 rate remains unmeasured; this is still offline simulation.
- PiPER X MuJoCo replay / RL / DSRL pipeline under
  `pipelines/piper_x_mujoco/` (the owner's `rjx` and `wyt` trees; code only —
  the scene assets and the v1.1 gripper mesh variant stay in the external asset
  root). The replay default is arms from `observation.state` and gripper from
  `action`: 64/101 picked on 1124-100, versus 0/9 with raw actions. Assets are
  materialised by `scripts/fetch_piper_x_assets.sh` and
  `scripts/install_piper_x_mujoco_assets.sh`; no weights or datasets are added.

## [0.2.0] — 2026-12-03

### Changed

- Adopted `jcheng-interfaces` v0.3.0 (2026-11-29): the pin moves to
  `>=0.3,<0.4` with contract hash `sha256:8bc92d…`. The tagged v0.3.0 schema
  still requires domain 42 and a lease, so the offline domain-43/`requires_lease:
  false` deviation is unchanged and remains asserted by `tests/test_contract.py`.
  No runtime change.
- Documentation sync (2026-11-30): README, ROADMAP and ACCEPTANCE record the
  v0.3.0 pin, the Jazzy image pin + Python 3.12 CI and the three-robot catalog
  (86 passed, 2 skipped on current `main`). No code or evidence change.
- CI pins `ros:jazzy-ros-base` by digest and the contract job uses Python 3.12,
  matching the Jazzy/Ubuntu 24.04 default toolchain. The ROS build already ran
  on `ros:jazzy-ros-base`.

### Added

- Multi-robot plant engine `jcheng_simulation_robots`: a `robot.yaml` catalog
  schema (`jcheng.simulation_robot.v1`), a generalized deterministic joint
  plant and scan model, a generic mock node, a Gazebo truth publisher and
  generic `robot.launch.py` / `display.launch.py` (ADR 0003).
- Robot catalog `robots/armpi_ultra/` and `robots/gate2_arm/`, each with a
  profile, text-only URDF, controller YAML, world and (ArmPi) sensor bridge.
  The migrated Gate-2 data keeps its MIT notice.
- `robots/piper_x/`: a catalog profile for the externally kept MIT Piper X
  description, an in-tree Gazebo wrapper that adds the `ros2_control` block,
  controller YAML (default `position_proportional_gain` 10) and a text-only
  world. The profile is catalogued without assets and launchable once
  `JCHENG_ASSET_ROOT` and the ament prefix exist.
- External-asset profiles: `model.requires_env`, `model.asset_prefix`,
  `model.joint_damping`, `controllers.default_gain`; the launch prepends the
  prefix to `AMENT_PREFIX_PATH`/`GZ_SIM_RESOURCE_PATH` and refuses a plant whose
  assets are missing. The fetch script now builds the
  `agx_arm_description` ament prefix shim.
- URDF normalisation (`jcheng_simulation_robots.model`): a 1 g placeholder
  inertial for geometry-less links and optional joint damping, applied in
  memory only; the external asset is never modified.
- Fail-closed staged startup for **every** Gazebo plant: `spawn` then the
  profile's `startup_order`, each stage gated on exit code 0 and a wall
  deadline; a support-process exit shuts the launch down.
- Gazebo backends now publish `/sim/truth/source` through `truth_publisher`
  (previously mock-only).
- `docs/MULTI_ROBOT.md` (schema and add-a-device guide),
  `docs/adr/0003-multi-robot-engine.md`, `tests/test_profiles.py`,
  `tests/test_urdf.py`, `tests/test_launch_wiring.py` and the engine package
  test `test/test_engine.py`.
- Offline evidence for the engine:
  `evidence/20261126_multi_robot_engine/README.md`.

### Changed

- `jcheng_simulation_bringup` and `jcheng_simulation_arm` are now thin
  compatibility wrappers that include the engine with a fixed robot id; their
  plant code, robot data and package tests moved into the engine/catalog.
- `scripts/check_repo_gate.sh` validates the whole catalog (every profile and
  controller profile) and scans all of `ros2_ws/src`; `simulation-ci` builds
  the three packages and smokes the engine's mock backend.
- `tests/test_limits_consistency.py`, `test_no_hardware.py`,
  `test_domain_isolation.py` and `test_plant.py` are parameterized by robot id
  or scan the whole source tree.
- `docs/robots/piper_x/README.md` points at the catalog as the way to add a
  device.

### Removed

- Per-package plant modules (`jcheng_simulation_bringup/`, the migrated
  `jcheng_simulation_arm/` implementation), `config/joint_limits.yaml`,
  `config/sim.yaml`, the duplicate URDF/world copies and
  `tests/test_arm_plant.py`; their content lives in the engine and the catalog.

## [0.1.0] — 2026-11-26

### Added

- Contract-compliant SIM repository skeleton: `capability.yaml` (class
  `offline`, domain 43), `VERSION`, four-document set, `LICENSE-REVIEW.md`,
  repository gate and `simulation-ci`.
- Deterministic mock plant: first-order joint model with vendor-derived
  position limits, 360-beam synthetic scan, `/sim/joint_command` setpoints,
  `/sim/joint_states`, `/sim/scan` and `/sim/truth/source=simulated`.
- Gazebo Harmonic backend: primitive-geometry ArmPi Ultra model, lab world,
  `gz_ros2_control` arm/gripper controllers, GPU lidar and wrist camera,
  `ros_gz_bridge` mapping and headless launch.
- Tests for the manifest contract, domain isolation, no-hardware boundary,
  joint/scan models, limits consistency and the documentation set.
- Offline validation evidence for the mock and Gazebo backends on
  Jazzy/Harmonic: `evidence/20261126_offline_validation/README.md`.
