#!/usr/bin/env python3
"""Per-episode grasp/release events for a LeRobot v3 UMS dataset (read-only).

The gripper channel is the last state column (servo degrees: ~0 closed,
~100 open). Events are threshold crossings:
  open  : previous < 20 and current >= 50
  close : previous > 50 and current <= 20

A "insertion candidate" is the first frame at/after the last close if a later
open exists (release), otherwise the last frame (the episode ends holding the
object). This is a kinematic candidate, not a visual tray-in-slot label.

Usage:
    python3 scripts/dtc_ums1127_events.py --dataset <dir> --out report.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    root = Path(args.dataset)
    data = pq.read_table(root / "data/chunk-000/file-000.parquet").to_pydict()
    states = np.array([list(x) for x in data["observation.state"]])
    episodes = np.array(data["episode_index"])
    meta = pq.read_table(root / "meta/episodes/chunk-000/file-000.parquet").to_pydict()
    from_ts = meta["videos/observation.images.top/from_timestamp"]
    lengths = meta["length"]

    results = []
    for episode in sorted(set(episodes.tolist())):
        mask = episodes == episode
        gripper = states[mask][:, 6]
        # The servo ramps over several frames, so classify runs and ignore the
        # intermediate band instead of requiring a one-frame 20->50 jump.
        # The recorded channel is inverted relative to the physical view:
        # ~0.2 means the fingers are open, high values mean closed. So
        # low->high is a grasp and high->low is a release.
        labels = np.where(gripper >= 50, 1, np.where(gripper <= 20, -1, 0))
        grasps, releases = [], []
        previous = 0
        for index, label in enumerate(labels):
            if label == 0:
                continue
            if previous == -1 and label == 1:
                grasps.append(index)
            elif previous == 1 and label == -1:
                releases.append(index)
            previous = int(label)
        candidate = releases[-1] if releases else (grasps[-1] if grasps else None)
        release_state = (
            [round(float(v), 3) for v in states[mask][candidate][:6]]
            if candidate is not None
            else None
        )
        results.append(
            {
                "episode_index": int(episode),
                "frames": int(mask.sum()),
                "video_from_s": round(float(from_ts[episode]), 3),
                "meta_length": int(lengths[episode]),
                "grasp_events": grasps,
                "release_events": releases,
                "release_found": bool(releases),
                "insertion_candidate_frame": candidate,
                "release_state_deg": release_state,
                "insertion_candidate_video_s": (
                    None
                    if candidate is None
                    else round(float(from_ts[episode]) + candidate / 30.0, 3)
                ),
            }
        )
    poses = [r["release_state_deg"] for r in results if r.get("release_state_deg")]
    cluster = None
    if poses:
        import statistics

        median = [statistics.median(col) for col in zip(*poses)]
        rms = [
            (sum((value - m) ** 2 for value, m in zip(pose, median)) / len(median)) ** 0.5
            for pose in poses
        ]
        cluster = {
            "median_release_pose_deg": [round(v, 3) for v in median],
            "rms_deg_min": round(min(rms), 3),
            "rms_deg_max": round(max(rms), 3),
            "note": (
                "all releases share one target pose; this identifies the "
                "insertion station without a pixel ROI"
            ),
        }
    payload = {
        "task": "DTC-20261206-G1",
        "workstream": "D-tray-insertion-frames",
        "release_pose_cluster": cluster,
        "offline_only": True,
        "hardware_access": False,
        "dataset": str(root),
        "gripper_channel": "observation.state[6] (servo degrees)",
        "method": (
            "run transitions on the inverted gripper channel; the last "
            "high->low crossing is the release/placement candidate"
        ),
        "caveat": (
            "not a visual slot label; needs the slot definition or an annotation "
            "to certify 'tray into slot'"
        ),
        "episodes": results,
    }
    text = json.dumps(payload, indent=2, sort_keys=True)
    if args.out:
        out = Path(args.out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(text + "\n", encoding="utf-8")
        print(f"wrote {out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
