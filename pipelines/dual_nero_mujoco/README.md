# Dual NERO MuJoCo layout pipeline

> Status: **Partially verified (offline simulation)** as of 2026-12-28. Two
> facing AgileX NERO 7-DoF arms with AGX grippers on a 1.2 × 1.2 m table, used
> to check mounting clearance and collisions. Not a Gazebo catalog robot, not a
> motion source and not hardware validation.

Layout: the arms face each other across the table with their base frames
1085 mm apart, each on a 260 × 100 × 12 mm riser. Two overhead gantry candidates
are modelled: `box_frame` (four corner posts) and `bridge` (two midline posts).

## Contents

| Path | Role |
|---|---|
| `config/mount_layout.yaml` | layout parameters (m, rad); the source for the scenes |
| `scripts/generate_mjcf.py` | builds both MJCF scenes from the layout and the external URDF |
| `scripts/verify_layout.py` | checks riser fit, M5 holes, clearances and zero-pose kinematics; needs no simulator |
| `scripts/sim_collision_scan.py` | three dynamic cases and a 10,000-pose collision scan |
| `sim/mjcf/`, `sim/urdf/` | generated scenes and a ROS 2 scene template |
| `docs/sim_collision_report.{md,json}` | recorded scan output |
| `docs/mount-and-calibration-spec.md` | mounting dimensions, frames, calibration plan and open items |
| `docs/dual-nero-3d-layout.html` | self-contained interactive layout drawing |

The files under `docs/` and the code comments are Chinese source material; this
README is the English summary.

## Run

```bash
cd pipelines/dual_nero_mujoco
python3 scripts/verify_layout.py          # numpy, PyYAML
python3 scripts/sim_collision_scan.py     # also mujoco==4.2.0; rewrites the report
```

Only regeneration needs the vendor URDF, which stays outside git
(pin and hashes: [`docs/robots/nero/SOURCES.yaml`](../../docs/robots/nero/SOURCES.yaml)):

```bash
bash ../../scripts/fetch_nero_assets.sh
python3 scripts/generate_mjcf.py
```

## Recorded result (MuJoCo 4.2.0, seed 42)

Share of 10,000 random dual-arm poses, sampled over the full URDF joint range,
that have at least one contact of the given kind:

| Contact | `box_frame` | `bridge` |
|---|---:|---:|
| Arm and gantry | 5.97% | 0.00% |
| Arm and table | 9.77% | 9.77% |
| Arm and arm | 0.04% | 0.04% |
| Self collision, including the arm's own riser | 0.01% | 0.01% |

- Prefer `bridge`: its posts are outside the reach of both arms. With
  `box_frame`, limit joint 1 or move the posts outward. The layout file still
  has `box_frame` as `default_type`, and the final gantry is undecided.
- A 181-point joint 2 sweep never touched the gantry or the overhead cameras
  with the beam underside at 1100 mm. The highest fingertip is 905 mm.
- The arms can collide. None of the 8,918 sampled poses with the fingertips on
  their own side of a 60 mm midline band collided, but that rule covers
  fingertips only; a controller must also bound the elbow and wrist.
- Moving straight from zero to the `work_grasp` pose touches the table, so real
  trajectories need a raised via point.

Random joint sampling is not a task distribution, so these rates are not
collision probabilities for real work.

## Limits

- Collision shapes are boxes, cylinders and capsules, not the vendor meshes. Do
  not use them for close-contact clearance.
- Joint ranges come from the pinned URDF. The arm controller reports slightly
  different limits; joint 6 reaches +55° there and +50° in the URDF.
- Contact forces and servo behaviour are not identified against the real arm.
- Camera models, wrist-camera mounts and all calibration results are open.
