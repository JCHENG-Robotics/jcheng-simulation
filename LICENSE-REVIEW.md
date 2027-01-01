# License review — jcheng-simulation

> Status: original code and documentation are **MIT** (owner decision,
> 2027-01-01); see [LICENSE](LICENSE). Excluded:
> `pipelines/piper_x_mujoco/{rjx,wyt}/mujoco`, derived from `agx_arm_sim`. Third-party items below keep their own
> licenses and remain to be verified.

## 1. Current facts

| Item | Fact |
|---|---|
| `LICENSE` file | MIT, `Copyright (c) 2026 Kewei (Jericho) Cheng` |
| Organization record | `.github/docs/license-review.md` |

## 2. Third-party inventory (to verify)

| Dependency | Use | Known/probable license | Risk |
|---|---|---|---|
| ROS 2 Jazzy | Simulation host | Apache-2.0 | Low; keep notices |
| Gazebo Sim (Harmonic) | Physics and sensors | Apache-2.0 | Low |
| `ros_gz` / `ros_gz_bridge` | ROS ↔ Gazebo transport | Apache-2.0 | Low |
| `gz_ros2_control` | Simulated controllers | Apache-2.0 | Low |
| `joint_state_broadcaster`, `joint_trajectory_controller` | Controllers | Apache-2.0 / BSD-3-Clause | Low |
| CycloneDDS | DDS (if enabled) | EPL-2.0 / EDL | Medium if distributed in an image |
| Vendor ArmPi Ultra meshes and URDF | **Not in this repository** | Vendor | Loaded read-only from the vendor workspace when needed; primitive geometry is used otherwise |
| `agx_arm_urdf` / `agx_arm_ros` / `piper_sdk` | Fetched to the external asset root, not in git | MIT | Low |
| `pyAgxArm` | Dependency of the PiPER X real-robot/DSRL path; not in git | LGPL-3.0 | Medium; review obligations if redistributed |
| PiPER X MuJoCo scene assets (camera mounts, table, tray, box) | External asset root, not in git | Owner's | Low/medium; provenance review |
| PiPER X v1.1 gripper mesh variant | `~/.local/share/jcheng/assets/piper_x/variants/5090-gripper-mesh-20261203/`, not in git | Owner's | Low; recorded in the asset library |
| `agx_arm_sim`-derived MuJoCo code | In-tree under permission; upstream not fetched | None upstream; used with permission (2026-12-03) | **Excluded from MIT** (2027-01-01); no license granted here |

No model weights, vendor meshes or vendor source files are part of this
repository.

### 2a. PiPER X MuJoCo pipeline (2026-12-03)

The code under `pipelines/piper_x_mujoco/` is the owner's working tree
(`rjx`/`wyt`). The upstream geometry and SDK dependencies are materialised
outside git by `scripts/fetch_piper_x_assets.sh`; the scene assets and the v1.1
gripper mesh variant stay in the asset root by
`scripts/install_piper_x_mujoco_assets.sh`. No weights, datasets or vendor
assets are copied into this repository. Open obligations: the LGPL-3.0
`pyAgxArm` dependency is not distributed here but is required by the real-robot
path; the scene assets' provenance is the owner's and should be recorded before
any image redistribution.

**Provenance (resolved 2026-12-03).** The owner confirms that the
`rjx/wyt/mujoco` code derived from `agx_arm_sim` (which has no LICENSE file
upstream) is used with permission. The permission terms are held with the
project's licence records; `agx_arm_sim` itself is still not fetched into the
asset bundle; the code stays in-tree under that permission. The permission
is not recorded as covering redistribution under MIT, so these directories are
excluded from this repository's license (owner decision, 2027-01-01); see
`THIRD_PARTY_NOTICES.md`.

## 3. Open questions

- [x] Confirm the ecosystem-wide license decision before v1.0 — MIT.
- [x] `agx_arm_sim`-derived code: `pipelines/piper_x_mujoco/{rjx,wyt}/mujoco` is
      excluded from the MIT grant. It can be included later if written permission
      for MIT redistribution is obtained.
- [ ] Decide whether simulation assets that derive from vendor geometry need a
      separate notice when they are eventually added.
- [x] Decide whether a `THIRD_PARTY_NOTICES.md` is required for a published
      simulation image. **Added 2026-11-26** for the MIT-derived Gate-2
      code.

## 4. Related

- [`.github/docs/license-review.md`](https://github.com/JCHENG-Robotics/.github/blob/main/docs/license-review.md)
- [Acceptance report](ACCEPTANCE.md)
- [README](README.md)
