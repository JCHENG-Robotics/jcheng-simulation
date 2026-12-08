# KIC Gazebo runtime joint-state verification

The offline probe validates PiPER X kinematic snapshots inside Gazebo Sim
8.15.0 with Bullet Featherstone. It loads the converted model into a
gravity-free world, resets all nine movable joints in `PreUpdate` and
reads the physics joint positions and world link poses in `PostUpdate`.
The Python runner compares the readbacks with the requested joint values
and the independent reference FK. [Gazebo Joint API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Joint.html)

The earlier transport probe established that the default world lacked a
joint setter service. The standalone probe sets positions through the
simulator's in-process `Joint::ResetPosition` API. It explicitly sets the
two gripper followers from the modeled relation and reads their distinct
positions back. Native mimic behavior, controller tracking, and physical
calibration remain outside this snapshot verification.
See the separate [native gripper mimic check](KIC-GAZEBO-NATIVE-MIMIC.md)
for the leader-only Bullet Featherstone and DART comparison.

## Result

The 34 deterministic cases include the zero pose, 33 cases with nonzero
arm coordinates, poses near joint bounds, and multiple commanded gripper
openings. Every case has nine joint readbacks and nine link pose readbacks,
including `base_link`.

| Quantity | Maximum measured error | Bound |
|---|---:|---:|
| Arm joint readback | 1.04e-7 rad | 1e-5 rad |
| Gripper joint readback | 2.98e-9 m | 1e-5 m |
| Link position | 4.44e-7 m | 1e-4 m |
| Link orientation | 9.37e-7 rad | 1e-4 rad |

Both Gazebo runs passed and produced identical report SHA-256 values
`c8bb8c22d54f905dbb07e46d612181815abc3db0242f5b4725f87eeaba100ab4`.
The [measured report](../evidence/20261208_kic_gazebo_runtime_states/report.json)
contains the joint inputs, readbacks and per-link errors. The model and
assets are resolved locally and the server uses an isolated Gazebo
partition on loopback.

## Reproduce

Use the Harmonic Gazebo Sim 8 SDK and the same pinned PiPER X assets used
by the [KIC acceptance protocol](KIC-ACCEPTANCE-PROTOCOL.md). On the Jazzy
simulation host, build the standalone probe and recreate the SDF in a
temporary working directory.

```bash
source /opt/ros/jazzy/setup.bash
kic_runtime_dir="$(mktemp -d)"
cmake -S tools/kic_gazebo_state_probe -B "$kic_runtime_dir/build"
cmake --build "$kic_runtime_dir/build"
python3 scripts/kic_gazebo_consistency.py --samples 0 \
  --work-dir "$kic_runtime_dir/conversion" \
  --out "$kic_runtime_dir/converted.json"
python3 scripts/kic_gazebo_runtime_states.py \
  --probe "$kic_runtime_dir/build/kic_gazebo_state_probe" \
  --sdf "$kic_runtime_dir/conversion/piper_x.sdf" \
  --out "$kic_runtime_dir/runtime-states.json"
```

The runner returns `PASS` for complete within-bound measurements,
`FAIL` for a measured discrepancy and `BLOCKED` when it cannot obtain
a complete physics readout. The evidence report records `native_mimic:
NOT_EVALUATED` and `physical_calibration: NO`. K2 and K3 still depend on
independent measured evidence.
