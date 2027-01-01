# PiPER X MuJoCo replay / RL / DSRL pipeline

Offline MuJoCo replay, visual-grasp RL and real-robot DSRL code for the AgileX
PiPER X cell, absorbed from the owner's 5090 working trees. This is **not** the
Gazebo robot catalog (`docs/robots/piper_x/`, `ros2_ws/src`); it is the MuJoCo
pipeline that consumes the recorded LeRobot datasets and the real PiPER arms.

Source trees (both the owner's own work, 2026-12-03):

| Directory | Source | Role |
|---|---|---|
| `rjx/` | 5090 `~/rjx/piper_x/mujoco` (A4) + the replay tools | MuJoCo scene/model and the replay kit source tree |
| `wyt/` | 5090 `~/wyt/piper_kit/{tools,mujoco}` (A14) | The v1.1 kit copy used for the 1124-100 replay; `tools/replay_kit.py` has the `--arm-source` fix |
| `dsrl_real/` | 5090 `~/wyt/piper_kit/dsrl_real` (A9) | DSRL real-robot loop, recorder, SAC, verify |
| `rl_grasp/` | 5090 `~/rjx/piper_x/rl_grasp` (A5) | Visual-grasp RL env/agents/train and diagnostics |

## Data groups (do not mix)

- **Stock fingers**: `1119`, `1119_tables`, `1123-50`, `piper_sim_mimicgen_20261122`,
  `mix_1119_sim25`, and every simulation run before 2026-11-24 18:25.
- **v1.1**: `1124-100` and every simulation scene after 2026-11-24 18:25
  (printed fingers + pad, camera-mount v2, tray).

`1123-50` and `1124-100` both replay through the same v1.1 MuJoCo scene in this
pipeline (the scene was synced to v1.1); the data groups remain separate for
training/comparison. The boundary evidence is in
`references/manipulation/piper-v11-sim-sync.md` in `jcheng-research`.

## Replay semantics

`tools/replay_kit.py` defaults to **arms from `observation.state`, gripper from
`action`**. The recorded `action` is the commanded target, not the achieved
pose; on 1124-100 it sits above the state by 3.4° on J2 (33.8 mm at the grasp).
The correct replay is:

```bash
PYTHONPATH=... python tools/replay_kit.py \
  --data /path/to/1124-100 --out runs/full1124_state --goal tray --arm-source state
```

Result on 1124-100: **64/101 picked, 68/101 placed, 0 picked-not-placed**;
raw `action` replay is 0/9. The residual 32 are a pad/box top-edge contact
limit of the sim, not the box macro geometry. Full record:
`references/manipulation/piper-v11-replay.md` in `jcheng-research`.

The recorded v1.1 box is **128×86×42.93 mm, outer wall 8.5 mm, inner 2.3 mm,
grid 16.8×16.8 mm** (12-cell plastic box).

**Baseline scene note.** The checked-in `wyt`/`rjx` scenes are the kit baseline
(124×82×45 mm box, 25 mm pads). The 64/101 figure was measured with the analysis
scene (128×86×44 mm box, 28.5 mm pads); `--scene-variant analysis` now
materialises that scene under `runs/<out>/scene_analysis/` and compiles it, so
no second XML tree is tracked in git:

```bash
--scene-variant analysis
```

It changes only the box size (`target_geom`) and shifts the pad collider rows
+1.75 mm outward (closed pad gap 25 → 28.5 mm); friction, controller gains and
the rest of the scene are unchanged. The generated scene and its parts are
hashed into `results.json` (`scene_variant`, `scene_variant_spec`,
`scene_file`, `source_hashes`). The checked-in baseline scene still passes the
ep0 smoke; do not quote 64/101 for a baseline-scene run.

## Assets (not in git)

The MuJoCo meshes, scene assets and URDF are materialised outside every git
repository, matching the repository policy:

```bash
# 1) upstream URDF / ROS / SDK / pyAgxArm at the pinned commits
bash scripts/fetch_piper_x_assets.sh

# 2) scene assets (the 11 MB mujoco/assets tree) + the v1.1 mesh variant,
#    then symlink them into rjx/ and wyt/
PIPER_X_SIM_SCENE=/path/to/piper_kit/mujoco/assets \
  bash scripts/install_piper_x_mujoco_assets.sh
```

`JCHENG_ASSET_ROOT` defaults to `~/.local/share/jcheng/assets`; the asset root
is `$JCHENG_ASSET_ROOT/piper_x`. The v1.1 variant is
`variants/5090-gripper-mesh-20261203/` (A6: `gripper_link1.stl`,
`gripper_link2.stl`, `gripper_pad_v11.stl`). The install script creates
`$ASSET_BASE/agx_arm_urdf_v1_1` from the fetched upstream plus that overlay and
symlinks `rjx/agx_arm_urdf`, `wyt/agx_arm_urdf`, `rjx/mujoco/assets`,
`wyt/mujoco/assets`. The symlinks are git-ignored.

The `mujoco/build/` and `mujoco/renders/` directories are generated and are not
tracked.

## Commands

```bash
cd pipelines/piper_x_mujoco/wyt
# PIPER_REPLAY_PYTHON overrides the interpreter; default is the current one.
PIPER_REPLAY_PYTHON=$(command -v python) python -B tools/replay_kit.py \
  --data /path/to/1124-100 --out runs/full1124_state --goal tray --arm-source state \
  --scene-variant analysis
```

MuJoCo 3.17.0 is required; the tool checks `mj.__version__`. The `--gap-warn-deg`
(default 2.0°) warns when the action–state gap at the grasp is large;
`--gap-strict` rejects the episode. `--bench-dz` raises table, tray and spawn
together (a workaround for the old 28 mm bench hypothesis, not the root cause).
`--scene-variant analysis` switches from the checked-in kit scene to the
128×86×44 mm box / 28.5 mm pad geometry used for the 64/101 run.

## Boundaries

- No model weights, recorded datasets or vendor assets are in this directory.
- `dsrl_real/` and `rl_grasp/` contain real-robot/CAN code; they are not part of
  the Gazebo simulation package and the repository's no-hardware gate applies to
  `ros2_ws/src`, not to this pipeline.
- Analysis scripts (`tools/report_*.py`, `record_camera_review.py`,
  `mujoco/scripts/eval/check_ckpt.py`, `rl_grasp/train/diag_spec_api.py`) carry
  the 5090 path defaults; override them for another machine.
- `rjx/mujoco/` and `wyt/mujoco/` are **not** covered by the repository's MIT
  license; see the `NOTICE.md` in each.
- License status and third-party notices: [LICENSE-REVIEW.md](../../LICENSE-REVIEW.md) and
  [THIRD_PARTY_NOTICES.md](../../THIRD_PARTY_NOTICES.md).
