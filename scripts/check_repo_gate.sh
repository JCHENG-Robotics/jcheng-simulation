#!/usr/bin/env bash
# Repository gate for jcheng-simulation. Run locally or from CI:
#
#   bash scripts/check_repo_gate.sh
#
# It looks at tracked files and at new files that are not ignored. It touches no robot or device.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

fail() { printf 'GATE FAIL: %s\n' "$*" >&2; exit 1; }
step() { printf '== %s\n' "$*"; }
repo_files() { git -c core.quotePath=off ls-files --cached --others --exclude-standard "$@"; }

step "secrets"
rc=0
hits="$(git grep --untracked -IlE 'ghp_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|-----BEGIN [A-Z ]*PRIVATE KEY-----')" || rc=$?
# 1 is "no match"; anything else is a hit or a failed scan.
[[ "$rc" -eq 1 ]] || fail "possible secret material (git grep rc=$rc): $hits"

# The no-hardware and domain-43 boundaries are enforced by tests/.
SRC="ros2_ws/src"
ENGINE="$SRC/jcheng_simulation_robots"

step "no vendor meshes or model weights"
bad="$(repo_files | grep -iE '\.(stl|dae|obj|pt|onnx|engine)$' || true)"
[[ -z "$bad" ]] || fail "keep these outside the repository:"$'\n'"$bad"

step "shell syntax"
repo_files '*.sh' | while IFS= read -r f; do bash -n "$f" || fail "bash -n $f"; done

step "python syntax"
python3 -m compileall -q "$SRC" tests

step "xml well-formedness"
python3 - <<'PY'
import xml.etree.ElementTree as ET
from pathlib import Path

files = sorted(Path("ros2_ws/src/jcheng_simulation_robots/robots").glob("*/urdf/*"))
files += sorted(Path("ros2_ws/src/jcheng_simulation_robots/robots").glob("*/worlds/*"))
assert files, "no catalog URDF or world found"
for path in files:
    ET.parse(path)
    print(f"parsed {path}")
PY

step "robot catalog"
PYTHONPATH="$SRC/jcheng_simulation_robots" python3 - <<'PY'
from pathlib import Path

from jcheng_simulation_robots.profile import load_catalog

root = Path("ros2_ws/src/jcheng_simulation_robots/robots")
profiles = load_catalog(root)
assert profiles, "empty robot catalog"
for robot_id, profile in sorted(profiles.items()):
    state = (
        "available"
        if profile.model_available
        else f"unavailable ({'; '.join(profile.missing_assets)})"
    )
    for controller_profile in ["default", *profile.controller_profiles]:
        selection = profile.resolve_controller(controller_profile)
        print(
            f"{robot_id}: joints={list(profile.joint_names)} "
            f"controller_profile={controller_profile} sha256={selection.sha256[:12]} "
            f"model={state}"
        )
PY

step "tests"
python3 -m pytest -q tests "$ENGINE/test"

step "relative links"
repo_files README.md README.zh-CN.md docs/ ':(glob)evidence/**/README.md' | grep '\.md$' | python3 -c '
import re, sys
from pathlib import Path

broken = []
for name in sys.stdin.read().splitlines():
    doc = Path(name)
    if not doc.is_file():
        continue
    for target in re.findall(r"\]\(([^)]+)\)", doc.read_text(encoding="utf-8")):
        path = target.split("#", 1)[0].split("?", 1)[0]
        if path and not re.match(r"[a-z]+:", target) and not (doc.parent / path).exists():
            broken.append(f"{name}: {target}")
sys.exit("broken relative links:\n" + "\n".join(broken) if broken else 0)
'

step "gate OK"
