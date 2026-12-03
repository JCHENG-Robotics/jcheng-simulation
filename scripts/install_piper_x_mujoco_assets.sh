#!/usr/bin/env bash
# Materialise the PiPER X MuJoCo scene assets and the v1.1 URDF overlay, then
# symlink them into pipelines/piper_x_mujoco/{rjx,wyt}. Nothing is written into
# git; the asset root defaults to ~/.local/share/jcheng/assets/piper_x.
#
#   bash scripts/fetch_piper_x_assets.sh                 # upstream URDF/ROS/SDK/pyAgxArm
#   PIPER_X_SIM_SCENE=/path/to/piper_kit/mujoco/assets \
#     bash scripts/install_piper_x_mujoco_assets.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PIPE="$ROOT/pipelines/piper_x_mujoco"
ASSET_BASE="${JCHENG_ASSET_ROOT:-$HOME/.local/share/jcheng/assets}/piper_x"

need() {
    command -v "$1" >/dev/null 2>&1 || { printf 'missing required command: %s\n' "$1" >&2; exit 1; }
}
need rsync
need find

URDF_DIR="$(find "$ASSET_BASE" -maxdepth 1 -type d -name 'agx_arm_urdf-*' -print 2>/dev/null | sort | tail -1)"
if [[ -z "$URDF_DIR" || ! -d "$URDF_DIR" ]]; then
    printf 'missing upstream URDF under %s\n' "$ASSET_BASE" >&2
    printf 'run scripts/fetch_piper_x_assets.sh first\n' >&2
    exit 1
fi

SCENE="${PIPER_X_SIM_SCENE:-$ASSET_BASE/sim_scene}"
if [[ -n "${PIPER_X_SIM_SCENE:-}" && -d "$PIPER_X_SIM_SCENE" && "$PIPER_X_SIM_SCENE" != "$ASSET_BASE/sim_scene" ]]; then
    mkdir -p "$ASSET_BASE/sim_scene"
    rsync -a "$PIPER_X_SIM_SCENE/" "$ASSET_BASE/sim_scene/"
    SCENE="$ASSET_BASE/sim_scene"
fi
if [[ ! -d "$SCENE" ]]; then
    printf 'missing scene assets: set PIPER_X_SIM_SCENE to the 11 MB mujoco/assets tree\n' >&2
    printf 'or place it at %s\n' "$ASSET_BASE/sim_scene" >&2
    exit 1
fi

VARIANTS="$ASSET_BASE/variants/5090-gripper-mesh-20261203"
V11="$ASSET_BASE/agx_arm_urdf_v1_1"
rsync -a --delete "$URDF_DIR/" "$V11/"
if [[ -d "$VARIANTS" ]]; then
    mkdir -p "$V11/agx_gripper/meshes"
    for f in gripper_link1.stl gripper_link2.stl gripper_pad_v11.stl; do
        if [[ -f "$VARIANTS/$f" ]]; then
            cp "$VARIANTS/$f" "$V11/agx_gripper/meshes/$f"
        else
            printf 'warning: %s missing; keeping the upstream mesh\n' "$VARIANTS/$f" >&2
        fi
    done
else
    printf 'warning: %s missing; the v1.1 gripper mesh overlay is not applied\n' "$VARIANTS" >&2
fi

ln -sfn "$V11" "$PIPE/rjx/agx_arm_urdf"
ln -sfn "$V11" "$PIPE/wyt/agx_arm_urdf"
ln -sfn "$SCENE" "$PIPE/rjx/mujoco/assets"
ln -sfn "$SCENE" "$PIPE/wyt/mujoco/assets"

printf 'assets ready:\n'
printf '  scene: %s\n' "$SCENE"
printf '  v1.1 URDF: %s\n' "$V11"
printf '  symlinks: rjx/agx_arm_urdf, wyt/agx_arm_urdf, rjx/mujoco/assets, wyt/mujoco/assets\n'
printf 'run the replay from pipelines/piper_x_mujoco/wyt (see README.md)\n'
