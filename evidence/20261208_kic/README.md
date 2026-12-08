# KIC-20261208-G1 evidence

Offline only. No device, CAN, serial, DDS robot domain or real motion. All
model/engine results are declared in `docs/KIC-ACCEPTANCE-PROTOCOL.md`.

| File | What it is | Verdict |
|---|---|---|
| `reference_fk.json` | Independent URDF FK, 34 deterministic configurations | reference |
| `urdf_integrity.json` | Joint tree, axes, limits, frames and source comparisons | structural, discrepancies recorded |
| `mujoco_consistency.json` | URDF FK vs MuJoCo 3.3.7 `mj_forward`, 334 configurations | PASS (4.74e−7 m / 8.89e−7 rad max) |
| `gazebo_consistency.json` | URDF vs real Gazebo/SDFormat conversion, 334 configurations | PASS (1.82e−10 m / 4.71e−8 rad max) |
| `gazebo_runtime_zero.json` | Real `gz sim` zero-state pose/info | PASS (zero only; arbitrary state BLOCKED) |
| `gripper_identity.json` | Model opening, MJCF pads, physical-gap claims, 103.08 mm status | model mapping only; physical calibration NOT_VERIFIED |
| `historical_fk.json` | 1127-20 canonical K1 reconstruction and MuJoCo comparison | K1 PASS; K2/K3 BLOCKED |
| `identifiability.json` | 64 sign candidates, 26 plausible offsets, 6×6 Jacobian | signs/offsets/TCP not identifiable |
| `ablation.json` | K0/K1/K1b/K3/K4/K5/K6 groups | unit correction dominates |

> **Pending re-measurement:** `ablation.json` was produced before
> `scripts/kic_ablation.py` named its TCP fields after the evaluated offset. Its
> `tcp150_*` keys were computed with `tcp_offset=0.0`, i.e. at the flange, so
> they must not be read as 150 mm tool values. The current script exports
> offset-neutral `tcp_*` fields plus `tcp_offset_m`, and defaults to the 150 mm
> tool; regenerate this file before citing those numbers.

The canonical reconstruction inputs (raw audit, mapping, per-frame arrays) are
in `jcheng-learning/evidence/20261208_kic/`. The benchmark reports are in
`jcheng-benchmark/evidence/benchmark_20261208_kic/`.

## Reproduce

```bash
# from the KIC simulation worktree
export JCHENG_ASSET_ROOT=$HOME/.local/share/jcheng/assets
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_reference_fk.py --out evidence/20261208_kic/reference_fk.json

PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_urdf_audit.py --sdf /tmp/kic_gazebo/piper_x.sdf \
  --out evidence/20261208_kic/urdf_integrity.json

PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  /path/to/python-with-mujoco scripts/kic_mujoco_consistency.py \
  --out evidence/20261208_kic/mujoco_consistency.json

# Gazebo requires ROS Jazzy sourced for xacro/gz
set +u; source /opt/ros/jazzy/setup.bash
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots:$PYTHONPATH \
  python3 scripts/kic_gazebo_consistency.py \
  --out evidence/20261208_kic/gazebo_consistency.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots:$PYTHONPATH \
  python3 scripts/kic_gazebo_runtime_zero.py --sdf /tmp/kic_gazebo/piper_x.sdf \
  --out evidence/20261208_kic/gazebo_runtime_zero.json

PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_gripper_audit.py \
  --historical-audit /path/to/jcheng-learning/evidence/20261208_kic/1127-20.audit.json \
  --out evidence/20261208_kic/gripper_identity.json

PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_identifiability.py \
  --reconstruction /path/to/jcheng-learning/evidence/20261208_kic/1127-20-reconstruction \
  --out evidence/20261208_kic/identifiability.json

PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_ablation.py \
  --audit /path/to/jcheng-learning/evidence/20261208_kic/1127-20.audit.json \
  --out evidence/20261208_kic/ablation.json
```

`kic_gazebo_consistency.py` writes the generated SDF under
`/tmp/kic_gazebo/piper_x.sdf`; the runtime-zero script consumes that file.

## Integrity

`SHA256SUMS` covers every JSON file in this directory. The source datasets are
outside git and are fingerprinted inside the JSON files. The two large engine
JSON files include per-configuration and per-link records used by the benchmark
export.
