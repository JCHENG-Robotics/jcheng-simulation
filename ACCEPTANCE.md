# Acceptance report — jcheng-simulation

> Status: **pass (offline simulation only)** as of 2026-12-06 for the v0.1.0
> evidence set; v0.2.0 reuses it, pin
> `jcheng-interfaces` v0.3.0. The last Gazebo/mock runs remain 2026-11-26; the
> 2026-11-28 Jazzy image/Python 3.12 CI change, the 2026-11-29 contract pin, the
> 2026-12-03 PiPER X MuJoCo pipeline and the 2026-12-05 analysis-scene
> reproduction were not re-run as plant evidence here.
> Operator: JerichoCheng. Reviewer: pending.
> Scope: the capability contract, the domain-43 boundary, the no-hardware
> boundary, the deterministic mock plant, the Gazebo Harmonic plant, one
> simulated arm trajectory, the migrated 2-DoF arm, the Piper X
> external-asset profile and the offline PiPER X MuJoCo replay / RL / DSRL
> pipeline.
> **No hardware was accessed and no hardware motion was commanded.** L5 is not
> applicable because this repository has no hardware path.

## PiPER X simulation evidence (2026-12-08, synced 2026-12-16)

The [RGB-D reserve stress test and fixture-depth diagnostic](https://github.com/JCHENG-Robotics/jcheng-simulation/blob/d050e1e5b023cff7efec913f6e9fb2fcbd78fd41/docs/OCM-C5-FIXTURE-DEPTH-CHECK.md) reached Simulation main through [PR #45](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/45) on 2026-12-10. The diagnostic flagged all 13 previously observed reserve exceedances across 520 offline replay combinations, and all 40 clean frames passed. C5 remains blocked. Physical camera calibration and insertion remain unverified.

Synced 2026-12-16. The merged RGB-D reserve stress test and fixture-depth
diagnostic above (PR #45, recorded by PR #49) is the only change since the
2026-12-10 sync. Repository gate: **272 passed, 9 skipped** (local run
2026-12-16); all 64 relative links resolve. Everything remains offline MuJoCo
with simulated motion commands; no device was opened, C5 remains blocked, and
physical camera calibration and insertion remain unverified.


Offline MuJoCo only, with simulated motion commands. These records extend the
acceptance scope; they do not change L5. Scene, engine and episode counts are
stated per study so no result is quoted outside its fixture.

| Study | Scene / engine | Trials | Result | Status |
|---|---|---|---|---|
| OCM same-view alignment | MuJoCo 3.17.0/EGL, simulated CRM fixture, marker cameras | 190 pose estimates per strategy (10 captures × 19 perturbations); 32 closed-loop runs (4 cases × 4 faults × 2 strategies); 4 C5 diagnostics | same-camera max XY 0.038 mm vs 0.366 mm independent view; C4 endpoint 0.091 mm; tilted tray margin −1.167 mm; 0 insertion commands | offline, pass for diagnosis only |
| OCM tray levelling | same | 27 runs (5 probes, 14 paired, 8 refinement) | nominal tilt 2.097° → 0.144°, XY 0.191 mm; C5 gate −0.449/−0.270 mm; 0 insertion commands | offline |
| OCM pre-insertion approach | same | 9 trials, 33 windows (18.15 s sim) per descent | four stations 80/60/40/30 mm; lowest air gap 30.725 mm; 68 valid RGB-D observations, Z error ≤ 0.0293 mm; 0 insertion commands | offline |
| OCM backup view | same | 3 cases × 4 stations | backup `south_east_high` 12/12 stations alone and paired; top view alone 0/12 | offline |
| OCM camera handover | same | 15 trials | 3 main-camera failures, 11 backup windows each; double failure stops at 58.322/58.341 mm; lowest gap 30.719 mm; 0 insertion commands | offline |
| OCM fixture witness | same | 12 trials | common +3 mm offset detected only with the third view (stop at 80.780–80.791 mm); all-three-route +3 mm still passes; lowest gap 30.725 mm | offline |
| OCM asynchronous delivery | same | 13 trials | sampling 25/32/40 ms; max frame age 50 ms, max per-decision span 30 ms; lowest gap 30.624 mm | offline |
| OCM camera clocks | same | 13 cases | offsets +85/−70/+35 ms, drift 140/−180/+90 ppm; max frame interval 12.506 ms, max authorization span 46.497 ms; lowest gap 30.624 mm; 0 insertion commands | offline |
| OCM C5 geometry budget | same | 13 mainline trials, 8 scored endpoints, 3 scenes | 129×87 mm slot, 0.50 mm/side, 4.89 mm depth; observation budget 0.727–0.738 mm; X margin −0.555 to −0.481 mm; 8/13 geometry rejections `NO_POSITIVE_ALIGNMENT_MARGIN`; other 5 blocked: 1 `C4_LEVEL_D_NOT_MET`, 4 `WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE` (13/13 blocked total) | offline |
| GSH C5 seating | MuJoCo 3.3.7, 1 ms steps, pinned CRM fixture | six scenario/bias pairs (24 + 24 + 12 + 12 + 12 + 12 cases) | negative edge: control 18/24 and 14/24, world-X feedback 24/24 in both bias settings; central and positive 12/12 in both arms; lowest treated margin 0.01282 mm | offline; physical reproduction pending |
| KIC G1.2 | NumPy/Python offline analysis; Gazebo Sim 8.15.0 snapshots | 586 drops / 94 unique states; 34 Gazebo cases; 7 mimic cases | lineage dedup reproduced; bimanual audit partial; snapshot pass (1.04e-7 rad); mimic PASS Bullet Featherstone, FAIL DART | offline; physical calibration NO, K2/K3 BLOCKED |
| DTC-CRM C2–C5 | MuJoCo 3.17 | 6 C2/C3 sweeps, 27 carry scenarios, 15 clearance probes, 1 Gazebo pair | C2 16 contact pairs/sweep; C3 5/6 lifted; C4 7.12 mm; C5 no seating (2.45 mm high); 0/27 at 0.40 mm | offline; force/clearance numbers await re-measurement after review corrections |

Unverified across all of the above: real fixture tolerances, physical
calibration, contact and insertion on the robot, true camera timestamp chains
and network queuing, and every result below the 30 mm station. No mock, replay
or simulation result is promoted to hardware. [Isaac Sim diagnosis](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/22) remains blocked after a clean installation.

## DTC simulation evidence (2026-12-07)

The 2026-12-07 [DTC report](docs/DTC-20261206-G1-REPORT.md) records a centered seating baseline and different 2 mm offset outcomes between Gazebo/Bullet and MuJoCo. No Isaac Sim scene ran. The results are simulator-specific and add no hardware acceptance.

## 1. Gates

| Gate | Command | Level | Result | Evidence |
|---|---|---|---|---|
| Contract, boundary and unit tests | `python3 -m pytest -q tests` | L0/L1 | pass (272 passed, 9 skipped in the gate environment, 2026-12-16) | `tests/` |
| PiPER X MuJoCo replay/RL/DSRL pipeline | `bash scripts/check_repo_gate.sh`; replay on 1124-100 | L1 | pass, offline — 64/101 picked / 68/101 placed with `--scene-variant analysis`; raw `action` 0/9 | `pipelines/piper_x_mujoco/` |
| PiPER X MuJoCo analysis-scene reproduction | full 101-episode replay with `--scene-variant analysis` | L1 | pass, offline — 64 picked / 68 placed / 0 dropped / 0 errors; per-episode equality with the 2026-12-03 run; scene/part hashes in `results.json` | `pipelines/piper_x_mujoco/wyt/tools/replay_kit.py`; `pipelines/piper_x_mujoco/README.md` |
| PiPER X MuJoCo baseline-scene full-101 | replay on the checked-in 124×82×45 scene | L1 | not measured; ep0 smoke 1/1; do not quote 64/101 for the baseline | `pipelines/piper_x_mujoco/README.md` |
| Dual NERO layout and collision scan | `pipelines/dual_nero_mujoco/scripts/verify_layout.py`; `sim_collision_scan.py` | L1 | partial, offline — layout checks pass; scan re-run 2026-12-28 on MuJoCo 4.2.0 reproduced the recorded report; simplified collision shapes, no comparison with the real arms | `pipelines/dual_nero_mujoco/docs/sim_collision_report.md`; `tests/test_dual_nero_layout.py` |
| Contract pin (v0.3.0) | `pytest tests/test_contract.py` | L0 | pass | `capability.yaml`; `tests/test_contract.py` |
| Repository gate | `bash scripts/check_repo_gate.sh` | L0 | pass | `scripts/check_repo_gate.sh` |
| URDF expansion | `xacro …` | L0 | pass (447 lines) | [evidence](evidence/20261126_offline_validation/README.md) |
| Robot and world SDF | `gz sdf -p …` | L0 | pass (589 / 159 lines) | same evidence |
| ROS build | `colcon build --packages-select jcheng_simulation_bringup` | L0 | pass | same evidence |
| Launch description | `ros2 launch … --show-args` | L0 | pass | same evidence |
| Mock backend end-to-end | `backend:=mock` on domain 43 | L2 | pass | same evidence |
| Gazebo backend end-to-end | `backend:=gz headless:=true` | L2 | pass | same evidence |
| Simulated arm trajectory | `FollowJointTrajectory` to `/sim/arm_controller` | L2 | pass | same evidence |
| Hardware | — | L5 | **not applicable** | No hardware path exists |

## 2. Verified claims

| Claim | Level | Evidence |
|---|---|---|
| The manifest declares `class: offline`, `hardware_access: none`, domain 43, no lease and a 500 ms mock command timeout | L0 | `capability.yaml`; `tests/test_contract.py` |
| The contract hash matches `jcheng-interfaces` v0.3.0, with the documented domain-43/lease deviation | L0 | `tests/test_contract.py`; `capability.yaml` |
| The launch refuses any domain other than 43 | L0 | `tests/test_domain_isolation.py`; launch source |
| No device path, serial/CAN/GPIO token, vendor topic, vendor mesh or model weight exists in the package | L0 | `tests/test_no_hardware.py`; gate |
| The joint limits in YAML, URDF and controllers agree | L0 | `tests/test_limits_consistency.py` |
| The mock plant clamps targets, bounds velocity and settles deterministically | L1 | `tests/test_plant.py` |
| The synthetic scan hits the obstacle and walls at the expected ranges | L1 | `tests/test_scan.py` |
| The mock backend publishes joint states, scan and `truth=simulated` on domain 43 | L2 | [evidence](evidence/20261126_offline_validation/README.md) |
| The Gazebo backend activates the arm and gripper controllers and publishes joint states, scan and camera topics | L2 | same evidence |
| A simulated joint trajectory reaches the requested point (`error_code: 0`) | L2 | same evidence |

## 3. Not verified

| Item | Reason | Risk |
|---|---|---|
| Geometric accuracy and link lengths | Primitive, provisional geometry | Cannot be used for reach, collision or calibration claims |
| Grasp and contact behavior | Single finger; no grasp test | A simulated grasp would not represent the real gripper |
| Servo dynamics, backlash, current and temperature | Not modeled | Joint-space motion looks better than the real arm |
| LiDAR and camera accuracy | Sensor models are approximate; no calibration | Perception thresholds tuned here may not transfer |
| External/wrist camera extrinsic | Nominal mount only | Perception TF cannot be validated |
| Mobile base, Nav2 and `/cmd_vel` | Not modeled in v0.1 | No base integration evidence |
| Robot-bound Humble timing and Pi 5 load | Host is Jazzy/Harmonic | Real-time behavior remains unknown |
| Controller-level joint-limit enforcement | `gz_ros2_control` logs that command limits are disabled | Gazebo commands are not clamped by the controller |
| `capability-manifest.v1` compliance | Intentional domain/lease deviation; the tagged v0.3.0 schema still requires domain 42 and a lease | Automated admission using the v0.3.0 schema would reject the manifest |
| Jazzy image/Python 3.12 CI path | Pinned 2026-11-28; the plant evidence above was produced before it | CI-toolchain behavior of the plants is not re-run here |
| SROS2 or a security boundary on domain 43 | Not implemented | Domain isolation is environment-based |

## 4. Limitations

- This repository is a simulator. It has no e-stop, brake, bumper or
  safety-rated stop and cannot validate any of them.
- All ROS data is simulated truth: `/sim` names and
  `/sim/truth/source=simulated`. Never quote it as hardware measurement.
- Mock and Gazebo use different command interfaces; there is no unified
  scenario adapter yet.
- The Gazebo path targets ROS 2 Jazzy + Gazebo Harmonic on the operator host;
  the robot runs Humble. CI pins the Jazzy image and Python 3.12, but this is
  not a robot-bound validation.
- The model has one gripper finger; `l_joint` is a future milestone.
- The camera mount and world dimensions are provisional.
- The Gazebo run emitted a `libEGL` headless-rendering warning; sensor topics
  still published, but rendering fidelity is unverified.
- The repository is MIT, except the `agx_arm_sim`-derived directories listed in
  `THIRD_PARTY_NOTICES.md`; third-party license items in `LICENSE-REVIEW.md` are
  not all verified.

## 5. Sign-off

| Role | Name | Date |
|---|---|---|
| Operator | JerichoCheng | 2026-11-30 |
| Reviewer | pending | — |

## 6. Machine-readable report

None. If one is produced later, it must validate against
`jcheng-interfaces/schemas/acceptance-report.v1.schema.json`.

## 7. Addendum — migrated 2-DoF arm plant (2026-11-26)

Second plant, added under [ADR 0002](docs/adr/0002-second-plant-migrated-arm.md).
Offline only; no hardware path. Full log excerpts:
[evidence/20261126_migrated_arm/README.md](evidence/20261126_migrated_arm/README.md).

| Gate | Command | Level | Result |
|---|---|---|---|
| Build | `colcon build --packages-select jcheng_simulation_arm` | L0 | pass |
| Package test (ROS sourced) | `python3 -m pytest -q ros2_ws/src/jcheng_simulation_arm/test` | L0/L1 | pass (9 tests) |
| URDF expansion | `xacro simple_arm.xacro` | L0 | pass (166 lines) |
| Robot and world SDF | `gz sdf -p …` | L0 | pass (181 / 68 lines) |
| Launch descriptions | `ros2 launch … --show-args` (both launches) | L0 | pass |
| Headless plant end-to-end | domain 43, controllers active after 3 s | L2 | pass |
| Simulated arm trajectory | `FollowJointTrajectory` to `[0.3, -0.2]` | L2 | pass (`error_code: 0`) |
| Repository gate | `bash scripts/check_repo_gate.sh` | L0 | pass (53 passed, 5 skipped without ROS) |

Not verified for this plant: geometric accuracy, grasp/contact, servo dynamics,
controller-level limit enforcement, runtime behavior of the `gain_0p1` /
`gain_0p2` profiles, GUI mode. At the time of this run `/sim/truth/source` was
not published by this plant (only the mock backend published it); the engine
addendum (§8) adds the truth publisher to every Gazebo backend. L5 remains
**not applicable**.

Sign-off: operator JerichoCheng, 2026-11-26; reviewer pending.

## 8. Addendum — multi-robot engine consolidation (2026-11-26)

The per-package plants were consolidated into one engine and a catalog under
[ADR 0003](docs/adr/0003-multi-robot-engine.md). Offline only; no hardware
path. Full log excerpts:
[evidence/20261126_multi_robot_engine/README.md](evidence/20261126_multi_robot_engine/README.md).

| Gate | Command | Level | Result |
|---|---|---|---|
| Build (engine + 2 wrappers) | `colcon build --packages-select jcheng_simulation_robots jcheng_simulation_bringup jcheng_simulation_arm` | L0 | pass |
| Repository + engine tests (ROS sourced) | `python3 -m pytest -q tests ros2_ws/src/jcheng_simulation_robots/test` | L0/L1 | pass (85 tests) |
| Catalog validation | `bash scripts/check_repo_gate.sh` | L0 | pass (2 profiles, 3 controller profiles) |
| `armpi_ultra` mock backend | engine, domain 43 | L2 | pass (joints, scan, truth) |
| `gate2_arm` mock backend | engine, domain 43 | L2 | pass (2 joints, no scan) |
| `gate2_arm` Gazebo backend | engine, headless | L2 | pass (3 s, JTC `error_code: 0`) |
| `armpi_ultra` Gazebo backend | engine, headless | L2 | pass (5 s, 3 controllers, scan + camera, JTC `error_code: 0`) |

The earlier single-package runs remain as historical evidence
([offline validation](evidence/20261126_offline_validation/README.md),
[migrated arm](evidence/20261126_migrated_arm/README.md)); their files moved
into the catalog and their startup path was replaced by the fail-closed chain.

Not verified in this addendum: geometric accuracy, grasp/contact, servo
dynamics, controller-level limit enforcement, runtime characterization of the
controller gain profiles, GUI mode. L5 remains **not applicable**.

Sign-off: operator JerichoCheng, 2026-11-26; reviewer pending.

## 9. Addendum — Piper X external-asset profile (2026-11-26)

Third catalog entry, pointing at the MIT description kept outside git. Offline
only; no hardware path. Details:
[evidence §11](evidence/20261126_multi_robot_engine/README.md) and
[docs/robots/piper_x/](docs/robots/piper_x/README.md).

| Gate | Command | Level | Result |
|---|---|---|---|
| Profile + controller validation without assets | `pytest -q tests` | L0/L1 | pass |
| Catalog reports `model=unavailable` without assets | `bash scripts/check_repo_gate.sh` | L0 | pass |
| External URDF expansion + wrapper (assets present) | engine test | L0 | pass |
| Mock backend (7 joints, truth, commands) | domain 43 | L2 | pass |
| Gazebo backend (controllers active, arm + gripper goals) | domain 43, headless | L2 | **partially verified** (residual ≤ ~0.04 rad; tracking uncharacterised) |

Not verified: mimic finger motion (physics-engine limitation), collision-mesh
fidelity, contact/grasp, tracking accuracy, CAN bridge and hardware. L5 remains
**not applicable**.

Sign-off: operator JerichoCheng, 2026-11-26; reviewer pending.

## 10. Related

- [README](README.md)
- [ROADMAP](ROADMAP.md)
- [Offline validation evidence](evidence/20261126_offline_validation/README.md)
- [Migrated arm evidence](evidence/20261126_migrated_arm/README.md)
- [Multi-robot engine evidence](evidence/20261126_multi_robot_engine/README.md)
- [Migration record](docs/MIGRATION-2026-11-26-baseline-arm.md)
- [Architecture](docs/ARCHITECTURE.md)
