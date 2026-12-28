#!/usr/bin/env bash
# Fetch the pinned NERO and AGX gripper URDF text (MIT) outside git.
# Needed only to regenerate the MJCF scenes in pipelines/dual_nero_mujoco.
#
#   bash scripts/fetch_nero_assets.sh
#   JCHENG_ASSET_ROOT=/path/to/assets bash scripts/fetch_nero_assets.sh
set -euo pipefail

REPO="https://github.com/agilexrobotics/agx_arm_urdf"
SHA="680fa925cd00db7e2628563d2edc5540963045de"
DEST="${JCHENG_ASSET_ROOT:-$HOME/.local/share/jcheng/assets}/nero/agx_arm_urdf-680fa925"

if [[ -e "$DEST" ]]; then
    echo "already present: $DEST"
else
    WORK="$(mktemp -d "${TMPDIR:-/tmp}/jcheng-nero.XXXXXX")"
    trap 'rm -rf "$WORK"' EXIT
    git init -q "$WORK"
    git -C "$WORK" remote add origin "$REPO"
    git -C "$WORK" sparse-checkout set nero/urdf agx_gripper/urdf
    git -C "$WORK" fetch -q --depth 1 --filter=blob:none origin "$SHA"
    git -C "$WORK" checkout -q --detach FETCH_HEAD
    [[ "$(git -C "$WORK" rev-parse HEAD)" == "$SHA" ]] || { echo "commit mismatch" >&2; exit 1; }
    mkdir -p "$DEST"
    cp -a "$WORK/LICENSE" "$WORK/nero" "$WORK/agx_gripper" "$DEST/"
fi

cd "$DEST"
sha256sum -c - <<'SUMS'
40a01570071775a1c76acc4aa047f3db8d0c2e9daa7b1cabd750c62a90975477  nero/urdf/nero_description.urdf
9029e40c95ccc29474bc16a487908313259b49df4d257eb07aab4dd020af480e  nero/urdf/nero_with_flange_description.xacro
e8ca1a5dad852e4afc88a56430b3f9a005b719c1c4fe648203b2bee0cff3b4c5  agx_gripper/urdf/agx_gripper_description.urdf
SUMS
