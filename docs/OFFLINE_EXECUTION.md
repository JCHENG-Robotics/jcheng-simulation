# Offline execution ladder (OCU Generation-1)

> Status: Experimental, 2026-12-06. Applies to `jcheng-simulation` only.
> No real robot, DDS domain or device is involved. The software stop described
> in the ecosystem docs is not an e-stop.

This document defines the graded offline execution capability added for
OCU-20261206-G1. A result at one level is evidence for that level only. In
particular, a mock pass is not a physics pass and a physics pass is not a
hardware pass.

## 1. Levels

| Level | Backend | What it executes | What a pass proves | What it cannot prove |
|---|---|---|---|---|
| L0 | `mock` | First-order joint plant from the robot profile, synthetic scan, wall-free FK | Sequencing, limits, command/observation plumbing, deterministic task logic | Contact, sensor physics, servo tracking, grasp success |
| L1 | `kinematic` | Exact joint targets, URDF forward kinematics, numeric IK | Waypoint reachability, joint-limit compliance, geometric placement in the declared scene | Dynamics, compliance, slip, calibration, real insertion forces |
| L2 | Gazebo (`backend:=gz`) | Harmonic physics with the profile controllers | Controller activation and physics-level motion plumbing in the cell world | Servo/backlash, measured geometry, real contact parameters |
| L3 | `replay` | Recorded joint samples replayed at their timestamps | A recording can be reproduced without a robot; gap/validity handling | That the recording was correct, or that a policy would close the loop |
| L4 | hardware | Reserved. Construction raises `HardwareAccessDenied` | Nothing offline | Everything |

The L2 Gazebo cell is launched, not driven by the offline runner:

```bash
ros2 launch jcheng_simulation_robots robot.launch.py \
  robot:=armpi_ultra backend:=gz headless:=true \
  world:=worlds/ocu_lab_cell.sdf
```

`world:=` is an existing launch argument; the profile's `jcheng_lab.sdf`
remains the default, so the OCU cell does not change any current launch.

## 2. Offline runner

```bash
# one run, structured record
python3 -m jcheng_simulation_robots.offline.smoke \
  --backend kinematic --seed 0 --out /tmp/ocu-run.json

# ten seeds, summary
python3 -m jcheng_simulation_robots.offline.smoke \
  --backend mock --seeds 10 --out /tmp/ocu-sweep.json

# a stable failure: occluded target
python3 -m jcheng_simulation_robots.offline.smoke \
  --backend kinematic --seed 5 --occlusion 0.2

# replay a joint-sample file (synthetic fixture by default)
python3 -m jcheng_simulation_robots.offline.smoke \
  --backend replay --replay tests/fixtures/offline/replay_armpi.jsonl
```

Exit codes: `0` all requested runs succeeded, `1` a task failure, `2` invalid
input. The runner imports neither `rclpy` nor any device library.

## 3. Task and scene

`offline/scene.py` defines the cell as data:

- table: 0.42 x 0.50 m top at z = 0.25 m, copied from `jcheng_lab.sdf`;
- tray: 0.128 x 0.086 x 0.044 m, copied from the MuJoCo analysis tray variant;
- target cube: 0.04 m, copied from `jcheng_lab.sdf`;
- shelf: 0.10 x 0.08 x 0.12 m with a top-opening 0.08 x 0.06 m slot;
- fixed side camera at (0.0, -0.55, 0.55) m looking at the pick zone;
- workspace bounds x 0.08–0.32, y -0.20–0.20, z 0.10–0.42 m.

The shelf, tray pose, camera pose and field of view are **engineering
assumptions**. They are recorded per key in `CellScene.provenance`, included in
the scene hash, and must be replaced by measurements before any geometric
accuracy claim. The object and slot positions were moved inside the URDF reach
envelope; the IK rejects unreachable targets instead of scaling the scene.

The task is `ocu_cell_pick_insert_v1`: home → pre-grasp → grasp → close → lift →
transfer → insert → release → retreat → home. The grasp is binary and the
insertion is checked against the declared slot aperture. This is a sequencing
and envelope test, not a contact model.

## 4. Perturbations

`offline/perturb.py` draws one seeded set per run and records it. Ranges are
engineering assumptions, not measured error distributions:

| Parameter | Default | Applies to | Rationale |
|---|---:|---|---|
| Object x/y offset | ±10 mm | True and perceived pose | placement uncertainty |
| Object yaw | ±0.15 rad | Scene identity | placement uncertainty |
| Camera translation | ±5 mm | Perceived pose | uncalibrated extrinsic |
| Camera rotation | ±0.01 rad | Recorded only | uncalibrated extrinsic |
| Depth scale error | ±2% | Perceived pose | depth scale |
| Grasp offset (slip) | ±4 mm | Object in gripper | grasp-pose deviation |
| Slot clearance delta | ±2 mm | Insertion aperture | tray/slot tolerance |
| Friction scale | ±15% | Recorded only (L0/L1 do not simulate friction) | physics uncertainty |
| Object mass scale | ±10% | Recorded only | physics uncertainty |
| Occlusion probability | 0 (enabled explicitly) | Perception validity | occlusion |
| Command latency | 0 steps (enabled explicitly) | Mock backend command queue | execution delay |
| Observation noise | 1 mrad | Mock joint observation | sensor noise |

The same scene, perturbation config and seed produce the same `run_id`.
`generated_at` is excluded from the id.

## 5. Stable outcomes

Two deterministic failure cases are covered by tests and evidence:

- **target_not_perceived** — occlusion is drawn from a seed hash; the task
  stops before any motion with `success=false`.
- **insertion_missed** — a seeded grasp slip moves the object beyond the slot
  aperture; the task reports the placement error and does not claim success.

Other bounded outcomes are `grasp_missed`, `pre_grasp_unreachable` and
`step_budget_exhausted`. A failure is a recorded result, not an exception.

## 6. Record schema

`jcheng.simulation.execution_record.v1` contains: `run_id`, `task`, `backend`
(name, level, physics, deterministic, hardware_access), `scene` (name, hash,
provenance), `robot_chain` (parsed URDF chain), `configuration`, `sample`,
`result`, `metrics`, `faults`, `limitations`, `hardware_access: none` and
`truth_source: simulated`.

## 7. Determinism

- L0: same targets, `dt` and seed → same positions and observation noise.
- L1: same targets and seed → same positions; no randomness.
- L3: the sample sequence is fixed; no wall clock is read.
- Gazebo is not bit-reproducible across hosts, renderers or versions; record
  the Gazebo and `gz_ros2_control` versions with any L2 run.

## 8. Known gaps

- No verified historical ArmPi joint recording exists locally, so L3 is
  exercised with a **synthetic** replay fixture only. The PiPER X MuJoCo replay
  pipeline is separate and external to this repository.
- The L1 grasp and insertion are geometric checks; there is no contact,
  friction, compliance or deformation model.
- The side camera has no measured extrinsic; the perturbation model is coarse.
- Gazebo ignores URDF command limits in `gz_ros2_control`; the L2 path is not a
  limit enforcement layer.
- No claim is made about real task success, cycle time, grasp reliability or
  safety.
