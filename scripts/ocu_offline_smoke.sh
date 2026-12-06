#!/usr/bin/env bash
# Headless offline smoke for the OCU execution ladder.
# Writes structured records; no ROS, no DDS, no device.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$ROOT/evidence/20261206_ocu_offline}"
mkdir -p "$OUT"

PYTHONPATH="$ROOT/ros2_ws/src/jcheng_simulation_robots" python3 -m jcheng_simulation_robots.offline.smoke \
  --backend kinematic --seeds 10 --out "$OUT/kinematic-sweep.json" >/dev/null
PYTHONPATH="$ROOT/ros2_ws/src/jcheng_simulation_robots" python3 -m jcheng_simulation_robots.offline.smoke \
  --backend mock --seeds 10 --out "$OUT/mock-sweep.json" >/dev/null

set +e
PYTHONPATH="$ROOT/ros2_ws/src/jcheng_simulation_robots" python3 -m jcheng_simulation_robots.offline.smoke \
  --backend kinematic --seed 5 --occlusion 0.2 --out "$OUT/failure-occlusion.json" >/dev/null
occlusion=$?
set -e
if [ "$occlusion" -ne 1 ]; then
  echo "expected the occlusion case to be a task failure (exit 1), got $occlusion" >&2
  exit 1
fi

# The replay backend is an observation source, not a closed-loop controller;
# check its cursor and gap semantics instead of claiming a task success.
PYTHONPATH="$ROOT/ros2_ws/src/jcheng_simulation_robots" python3 - "$ROOT" "$OUT" <<'PY'
import json
import sys
from pathlib import Path

from jcheng_simulation_robots.offline.backends import build_backend
from jcheng_simulation_robots.offline.kinematics import load_chain
from jcheng_simulation_robots.offline.profile_fixture import load_default_profile
from jcheng_simulation_robots.offline.runner import load_replay_samples

root, out = Path(sys.argv[1]), Path(sys.argv[2])
profile = load_default_profile()
chain = load_chain(profile.urdf)
samples = load_replay_samples(root / "tests" / "fixtures" / "offline" / "replay_armpi.jsonl")
backend = build_backend(
    "replay",
    profile,
    chain,
    replay_samples=samples,
    replay_joint_names=profile.joint_names,
    replay_source_class="synthetic",
    replay_gap_steps=(3,),
)
seen = [backend.step({name: 0.0 for name in profile.joint_names}, 0.02) for _ in range(4)]
record = {
    "level": backend.info.level,
    "source_class": "synthetic",
    "samples": len(samples),
    "last_t_s": seen[-1].t_s,
    "gap_seen": any(not observation.valid for observation in seen),
    "faults": list(seen[-1].faults),
    "claim": "replay cursor and validity only; not a task success",
}
(out / "replay.json").write_text(json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8")
assert record["gap_seen"], record
print("replay", record["samples"], "samples, gap at cursor 3")
PY

echo "wrote $OUT"
