# KIC G1.2 evidence — simulation

Offline only. No robot, device, CAN, serial or robot DDS access.

| File | Meaning |
|---|---|
| `calibration_synthetic.json` | synthetic recovery/gauge/outlier/poor-excitation/sign behavior |
| `calibration_validation.json` | per-unit errors, covariance coverage, multi-start, robust loss, held-out |
| `observation_protocol.json` | 6/20/50-pose information analysis and channel ablations |
| `uncertainty.json` | sensitivity, base/TCP stacked rank, Monte Carlo, TCP candidate separations |
| `bimanual_audit.json` | 14-D per-arm FK, swap, relative pose under model-default bases |
| `gazebo_runtime_blocker.json` | isolated Gazebo interface probe |
| `diagnostic.json` / `.md` | standard read-only diagnostic export |

## Reproduce

```bash
cd jcheng-simulation/.worktrees/kic-g12-sim
export JCHENG_ASSET_ROOT=$HOME/.local/share/jcheng/assets
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_calibration_synthetic.py --out evidence/20261208_kic_g12/calibration_synthetic.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_calibration_validation.py --out evidence/20261208_kic_g12/calibration_validation.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_observation_protocol.py --out evidence/20261208_kic_g12/observation_protocol.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_uncertainty.py --reconstruction /path/to/1127-20-reconstruction \
  --out evidence/20261208_kic_g12/uncertainty.json
PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
  python3 scripts/kic_bimanual_audit.py --dataset /path/to/1119 --dataset /path/to/1123-50 \
  --dataset /path/to/1124-100 --out evidence/20261208_kic_g12/bimanual_audit.json
```

`SHA256SUMS` covers every file in this directory. All synthetic-only surfaces
are labelled in the JSON.
