# KIC Gazebo native gripper mimic verification

The probe drives only the PiPER X gripper leader and measures whether the
physics backend couples the two followers. The arm joints stay at a fixed
configuration. Each of seven cases runs for 500 simulation steps of 1 ms.
The leader-only velocity command opens from 0 to 100 mm and closes through
50 mm back to 0. Neither follower receives a reset, velocity command or
position command in this mode. Gazebo Harmonic documents native mimic
support for Bullet Featherstone. [Gazebo Harmonic release notes](https://github.com/gazebosim/gz-harmonic/blob/main/release_notes.md)

The probe reads all three gripper joints after the hold. It checks that the
leader and arm reached their targets first. It then compares each measured
follower with the SDF ratio applied to the **measured** leader coordinate,
using a tolerance of 1e-5 m. A missing readback or an unsettled leader is
`BLOCKED`. A measured follower discrepancy after the leader reaches its
target is `FAIL`.

## Result on Gazebo Sim 8.15.0 and gz-physics 7.8.0

Both tests used the same converted SDF and the same leader commands.

| Physics backend | Peak leader target error | Peak follower relation error | Result |
|---|---:|---:|---|
| Bullet Featherstone | 7.15e-8 m | 5.31e-14 m | PASS |
| DART | 4.40e-12 m | 5.00e-2 m | FAIL |

At the 100 mm opening, Bullet Featherstone measured approximately +50 mm and
−50 mm at the two follower joints. In DART, the leader reached approximately
100 mm while both follower coordinates remained within 0.002 mm of zero.
Gazebo also logged that the chosen engine did not support the mimic
constraint in the DART run.

Both backend results repeated byte for byte. The existing 34-case
explicit-reset report also retained its original digest. The
[Bullet report](../evidence/20261208_kic_gazebo_native_mimic/bullet-featherstone.json)
and [DART report](../evidence/20261208_kic_gazebo_native_mimic/dartsim.json)
contain all poses and the follower error relative to the measured leader.
The experiment was an unloaded simulation check. Physical opening,
closed gap, contact and hardware motion remain outside its scope.

## Reproduce

Follow the [Gazebo runtime setup](KIC-GAZEBO-RUNTIME-STATES.md#reproduce) to
build the probe and generate the pinned PiPER X SDF. Run both backends in
separate isolated simulator processes.

```bash
python3 scripts/kic_gazebo_runtime_states.py \
  --probe "$kic_runtime_dir/build/kic_gazebo_state_probe" \
  --sdf "$kic_runtime_dir/conversion/piper_x.sdf" \
  --native-mimic --physics bullet-featherstone \
  --out "$kic_runtime_dir/native-mimic-bullet.json"

python3 scripts/kic_gazebo_runtime_states.py \
  --probe "$kic_runtime_dir/build/kic_gazebo_state_probe" \
  --sdf "$kic_runtime_dir/conversion/piper_x.sdf" \
  --native-mimic --physics dartsim \
  --out "$kic_runtime_dir/native-mimic-dart.json"
```

The DART comparison returned exit 1 for the measured mismatch. The
Bullet Featherstone comparison returned exit 0. K2 and K3 still require
independent physical evidence.
