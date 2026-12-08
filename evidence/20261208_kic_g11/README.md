# KIC G1.1 evidence — simulation

Offline only. No device, robot DDS, CAN, serial or real motion.

| File | What it is | Result |
|---|---|---|
| `calibration_synthetic.json` | Solver recovery, gauge, outlier, poor-excitation and sign-search cases | synthetic behavior PASS |
| `uncertainty.json` | Joint sensitivity, base/TCP gauge, bounded Monte Carlo, TCP candidate separations | ranges, not physical probability |
| `observation_protocol.json` | 6/20/50-pose information analysis and position/orientation ablations | full 6D required; standard/high protocols |
| `gazebo_runtime_blocker.json` | Isolated Gazebo service/topic probe | BLOCKED: no joint setter; mimic unsupported |

> **Pending re-measurement:** `uncertainty.json` and
> `observation_protocol.json` predate the review fixes that split translation
> from angular Jacobian rows, use an SO(3) angle instead of the Frobenius
> distance, and export separate joint/TCP sigma bounds. The committed
> `parameter_sigma` entries are still valid inputs, so the doc tables were
> re-derived from them (joint σ 0.0228/0.00248/0.00047 rad; TCP σ
> 3.91/0.493/0.090 mm), but both JSON files must be regenerated before the new
> fields are cited. The base/TCP rank in `uncertainty.json` was also computed at
> a single pose; it is now stacked over the sampled poses, so the committed rank
> 3 describes fixed orientation only.

## Reproduce

```bash
cd jcheng-simulation/.worktrees/kic-g11-sim
export JCHENG_ASSET_ROOT=$HOME/.local/share/jcheng/assets
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_calibration_synthetic.py \
  --out evidence/20261208_kic_g11/calibration_synthetic.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_uncertainty.py \
  --reconstruction /path/to/1127-20-reconstruction \
  --out evidence/20261208_kic_g11/uncertainty.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_observation_protocol.py \
  --out evidence/20261208_kic_g11/observation_protocol.json
# Gazebo needs ROS Jazzy sourced
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots:$PYTHONPATH \
  python3 scripts/kic_gazebo_runtime_blocker.py \
  --sdf /tmp/kic_gazebo/piper_x.sdf \
  --out evidence/20261208_kic_g11/gazebo_runtime_blocker.json
```

`SHA256SUMS` covers every file in this directory. The synthetic-only boundary
is recorded inside each JSON.
