# License review — jcheng-simulation

> Status: **pending** as of 2026-11-26.
> This repository deliberately ships **no `LICENSE`** while the organization
> license review is open, matching `jcheng-interfaces`, `jcheng-system`,
> `jcheng-perception`, `jcheng-ops` and `.github`.

## 1. Current facts

| Item | Fact |
|---|---|
| `LICENSE` file | Absent by design |
| Organization policy | `.github/docs/license-review.md` — no `LICENSE` in the new repositories until the review is approved |
| Exception | `jcheng-mobile` retains an MIT `LICENSE` added at initialization; `jcheng-manipulation` is the frozen MIT baseline |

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

**Blocking provenance question.** `wyt/piper_kit/BASE_SNAPSHOT.txt` on the 5090
records the `rjx/piper_x/{mujoco,agx_arm_urdf}` trees as a read-only copy of a
"师兄版本" tree. This repository's own `scripts/fetch_piper_x_assets.sh`
deliberately **does not** fetch `agx_arm_sim` because that upstream has no
LICENSE file. If the MuJoCo code in
`pipelines/piper_x_mujoco/{rjx,wyt}/mujoco` derives from `agx_arm_sim`, it cannot
be redistributed without permission. Confirm the provenance (own rewrite vs
derived) or obtain permission **before merging this branch or publishing a
simulation image**. Until then this pipeline is a review-pending landing, not a
released component.

## 3. Open questions

- [ ] Confirm the ecosystem-wide license decision before v1.0.
- [ ] Decide whether simulation assets that derive from vendor geometry need a
      separate notice when they are eventually added.
- [x] Decide whether a `THIRD_PARTY_NOTICES.md` is required for a published
      simulation image. **Added 2026-11-26** for the MIT-derived Gate-2 code;
      it does not add a root `LICENSE` and does not decide the repository's own
      license.

## 4. Related

- [`.github/docs/license-review.md`](https://github.com/JCHENG-Robotics/.github/blob/main/docs/license-review.md)
- [Acceptance report](ACCEPTANCE.md)
- [README](README.md)
