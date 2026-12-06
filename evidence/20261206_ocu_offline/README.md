# OCU offline execution evidence — 2026-12-06

> Offline only. No real robot, no DDS domain, no device. The software stop is
> not an e-stop. L0/L1 results are not physics or hardware validation.

## Environment

- Repository: `jcheng-simulation`
- Branch: `feat/ocu-g1-offline-execution-20261206`
- Base: `origin/main` `17edc90a01a90698fa240a8b0342a0c76c8510af`
- Host: Ubuntu 24.04, Python 3.12.3, 16 cores, RTX 3060 (unused)
- ROS 2 Jazzy host toolchain; Gazebo SDF parser available

## Commands

```bash
bash scripts/ocu_offline_smoke.sh
source /opt/ros/jazzy/setup.bash
gz sdf -p ros2_ws/src/jcheng_simulation_robots/robots/armpi_ultra/worlds/ocu_lab_cell.sdf
python3 -m pytest -q tests
bash scripts/check_repo_gate.sh
```

## Results

| Case | Backend | Seeds | Success | Notes |
|---|---|---:|---:|---|
| Nominal cell pick/insert | `kinematic` (L1) | 0–9 | 10/10 | reason `inserted`; max IK residual below 2 mm |
| Nominal cell pick/insert | `mock` (L0) | 0–9 | 10/10 | same seeds; more steps because of the first-order lag |
| Occluded target | `kinematic` | seed 5 | 0/1 | stable `target_not_perceived`, no motion |
| Grasp slip 30 mm | `kinematic` | seed 0 | 0/1 | stable `insertion_missed`, grasped but not inserted |
| Replay cursor | `replay` (L3) | fixture | n/a | 25 synthetic samples; gap flag at cursor 3 |
| OCU cell SDF | Gazebo parser | n/a | valid | `gz sdf -p` exit 0; inline primitives only |

Raw records: `kinematic-sweep.json`, `mock-sweep.json`,
`failure-occlusion.json`, `replay.json` in this directory.

The replay fixture is **synthetic** (`tests/fixtures/offline/README.md`). No
historical ArmPi recording is present locally, so the L3 slot is exercised for
cursor and validity semantics only; it is not evidence of historical replay
fidelity.

## What this proves

- The same task, scene and seed produce a structured record with an
  input-derived `run_id` and an explicit backend level.
- The L1 runner reaches the declared cell targets using URDF FK/IK and reports
  joint-space and placement errors.
- Occlusion and grasp slip terminate deterministically with stable reason codes
  instead of exceptions.
- The hardware backend cannot be constructed offline.

## What this does not prove

- Contact, friction, grasp force, slip dynamics or insertion compliance.
- Gazebo tracking accuracy or controller-level limit enforcement.
- Any measured cell dimension, camera extrinsic or real task success.
- That a policy closes the loop; the L3 backend replays observations only.
