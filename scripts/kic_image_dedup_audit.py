#!/usr/bin/env python3
"""KIC-20261208-G1.2: image-level verification of the 586-frame dedup.

This reproduces the importer's duplicate-image decision with the actual video
frames and hashes, then checks the kept sequence against the native dataset.

It is read-only.  It does not decode or modify the source provenance.

Usage:
    PYTHONPATH=src python3 scripts/kic_image_dedup_audit.py \
      --raw /path/to/piper_20261129_085556_train \
      --native /path/to/own-real-piper_x-20261129-000004 \
      --out evidence/20261208_kic_g12/image_dedup_audit.json
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import pyarrow.parquet as pq

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

CALIBRATION_DEG = {
    "joint1": (-150.0, 150.0),
    "joint2": (0.0, 180.0),
    "joint3": (-170.0, 0.0),
    "joint4": (-100.0, 100.0),
    "joint5": (-65.0, 65.0),
    "joint6": (-100.0, 130.0),
}


def canonicalize(values):
    import numpy as _np
    array = _np.asarray(values, dtype=float)
    lower = _np.asarray([CALIBRATION_DEG[f"joint{i}"][0] for i in range(1, 7)])
    upper = _np.asarray([CALIBRATION_DEG[f"joint{i}"][1] for i in range(1, 7)])
    arm = _np.radians(lower + (array[..., :6] + 100.0) / 200.0 * (upper - lower))
    grip = _np.clip(array[..., 6], 0.0, 100.0) / 100.0 * 0.0995
    return _np.concatenate([arm, grip[..., None]], axis=-1)


CAMERAS = ("observation.images.top", "observation.images.left_wrist")
FIELD_NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper")


def _hash_frame(frame: np.ndarray) -> str:
    return hashlib.sha256(frame.tobytes()).hexdigest()


def _video_hashes(path: Path) -> list[str]:
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise RuntimeError(f"cannot open {path}")
    hashes = []
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        hashes.append(_hash_frame(frame))
    capture.release()
    return hashes


def _native(root: Path) -> list[dict[str, object]]:
    episodes = []
    for episode_dir in sorted(root.glob("episodes/ep_*")):
        frames = []
        with (episode_dir / "frames.jsonl").open(encoding="utf-8") as handle:
            for line in handle:
                frames.append(json.loads(line))
        episodes.append({"dir": episode_dir, "frames": frames})
    return episodes


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--raw", required=True)
    parser.add_argument("--native", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    raw_root = Path(args.raw)
    native_root = Path(args.native)
    data = pq.read_table(raw_root / "data/chunk-000/file-000.parquet").to_pydict()
    states = np.asarray(data["observation.state"], dtype=np.float64)
    episode_index = np.asarray(data["episode_index"], dtype=np.int64)
    timestamps = np.asarray(data["timestamp"], dtype=np.float64)
    meta_rows = pq.read_table(raw_root / "meta/episodes/chunk-000/file-000.parquet").to_pylist()
    meta = {int(row["episode_index"]): row for row in meta_rows}
    fps = 30.0
    # Precompute hashes for every video file actually referenced.
    video_hashes: dict[tuple[str, int], list[str]] = {}
    video_files: dict[tuple[str, int], str] = {}
    for row in meta_rows:
        for camera in CAMERAS:
            file_index = int(row[f"videos/{camera}/file_index"])
            key = (camera, file_index)
            if key in video_hashes:
                continue
            path = raw_root / "videos" / camera / "chunk-000" / f"file-{file_index:03d}.mp4"
            video_hashes[key] = _video_hashes(path)
            video_files[key] = path.relative_to(raw_root).as_posix()
    native_episodes = _native(native_root)
    if sorted(meta) != list(range(len(native_episodes))) or set(episode_index) != set(meta):
        parser.error("raw rows, raw episode metadata and native episode counts must agree")
    native_all = np.concatenate([np.asarray([f["observation"]["state"] for f in episode["frames"]], dtype=np.float64) for episode in native_episodes])
    native_keys = {tuple(np.round(row, 8)) for row in native_all}
    episodes = []
    total_kept = 0
    total_dropped = 0
    total_duplicate_camera = {camera: 0 for camera in CAMERAS}
    total_unique_dropped = 0
    sample_checks = []
    for episode in sorted(meta):
        raw_indices = np.flatnonzero(episode_index == episode)
        native = native_episodes[episode]
        native_states = np.asarray([f["observation"]["state"] for f in native["frames"]], dtype=np.float64)
        previous = {camera: None for camera in CAMERAS}
        previous_frame = {camera: None for camera in CAMERAS}
        kept = []
        dropped = []
        for raw_index in raw_indices:
            duplicate_cameras = []
            hashes = {}
            meta_row = meta[episode]
            for camera in CAMERAS:
                file_index = int(meta_row[f"videos/{camera}/file_index"])
                start_s = float(meta_row[f"videos/{camera}/from_timestamp"])
                frame_index = int(round((start_s + float(timestamps[raw_index])) * fps))
                video = video_hashes[(camera, file_index)]
                if frame_index < 0 or frame_index >= len(video):
                    raise RuntimeError(f"episode {episode}: frame {frame_index} outside {camera} video")
                hashes[camera] = video[frame_index]
                if previous[camera] == hashes[camera]:
                    duplicate_cameras.append(camera)
            if duplicate_cameras:
                for camera in duplicate_cameras:
                    total_duplicate_camera[camera] += 1
                dropped.append(
                    {
                        "episode": int(episode),
                        "raw_index": int(raw_index),
                        "frame_index": int(data["frame_index"][raw_index]),
                        "timestamp_s": float(timestamps[raw_index]),
                        "duplicate_cameras": duplicate_cameras,
                        "hash": hashes,
                        "previous_frame": dict(previous_frame),
                        "previous_kept_hash": dict(previous),
                    }
                )
                continue
            kept.append(int(raw_index))
            for camera in CAMERAS:
                previous[camera] = hashes[camera]
                previous_frame[camera] = int(data["frame_index"][raw_index])
        kept_states = canonicalize(states[kept]) if kept else np.zeros((0, 7))
        state_match = bool(
            len(kept_states) == len(native_states)
            and (len(kept_states) == 0 or np.allclose(kept_states, native_states, atol=1e-9, rtol=0))
        )
        kept_steps = []
        for first, second in zip(kept_states, kept_states[1:]):
            kept_steps.append(float(np.linalg.norm(second - first)))
        baseline_step = float(np.median(kept_steps)) if kept_steps else 0.0
        for item in dropped:
            raw_index = int(item["raw_index"])
            canonical_raw = canonicalize(states[raw_index])
            previous_kept = max((index for index in kept if index < raw_index), default=None)
            next_kept = min((index for index in kept if index > raw_index), default=None)
            previous_state = canonicalize(states[previous_kept]) if previous_kept is not None else None
            next_state = canonicalize(states[next_kept]) if next_kept is not None else None
            jump = (
                float(np.linalg.norm(next_state - previous_state))
                if previous_state is not None and next_state is not None
                else None
            )
            gripper_span = (
                float(abs(float(states[next_kept][6]) - float(states[previous_kept][6])))
                if previous_kept is not None and next_kept is not None
                else None
            )
            unique = tuple(np.round(canonical_raw, 8)) not in native_keys
            if unique:
                total_unique_dropped += 1
            item.update(
                {
                    "unique_state_in_native": unique,
                    "raw_state_canonical": [float(value) for value in canonical_raw],
                    "previous_kept_raw_index": previous_kept,
                    "next_kept_raw_index": next_kept,
                    "state_jump_prev_next": jump,
                    "baseline_kept_step": baseline_step,
                    "gripper_raw_span_prev_next": gripper_span,
                    "dropped_during_gripper_motion": bool(gripper_span is not None and gripper_span >= 5.0),
                }
            )
        raw_duration = float(timestamps[raw_indices[-1]] - timestamps[raw_indices[0]]) if len(raw_indices) else 0.0
        native_duration = (
            (int(native["frames"][-1]["t_ns"]) - int(native["frames"][0]["t_ns"])) / 1e9
            if native["frames"]
            else 0.0
        )
        total_kept += len(kept)
        total_dropped += len(dropped)
        # Sample native PNG hash vs the raw frame hash; this is an image-level
        # check, not just a state/count match.
        if kept and native["frames"]:
            sample_index = 0
            native_frame = native["frames"][sample_index]
            image_path = native["dir"] / native_frame["observation"]["images"]["top"]["path"]
            image = cv2.imread(str(image_path))
            raw_row = meta[episode]
            file_index = int(raw_row["videos/observation.images.top/file_index"])
            start_s = float(raw_row["videos/observation.images.top/from_timestamp"])
            frame_index = int(round((start_s + float(timestamps[kept[0]])) * fps))
            raw_hash = video_hashes[("observation.images.top", file_index)][frame_index]
            native_hash = _hash_frame(image) if image is not None else None
            sample_checks.append(
                {
                    "episode": int(episode),
                    "path": image_path.relative_to(native_root).as_posix(),
                    "native_hash": native_hash,
                    "raw_hash": raw_hash,
                    "equal": native_hash == raw_hash,
                }
            )
        episodes.append(
            {
                "episode": int(episode),
                "raw_frames": len(raw_indices),
                "kept_frames": len(kept),
                "native_frames": len(native_states),
                "dropped_frames": len(dropped),
                "dropped_unique_state": sum(1 for item in dropped if item["unique_state_in_native"]),
                "kept_count_matches_native": len(kept) == len(native_states),
                "kept_state_sequence_matches_native": state_match,
                "raw_duration_s": raw_duration,
                "native_duration_s": native_duration,
                "temporal_compression_s": raw_duration - native_duration,
                "baseline_kept_step": baseline_step,
                "dropped_events": dropped,
            }
        )
    unique_dropped_events = [
        event
        for episode in episodes
        for event in episode["dropped_events"]
        if event["unique_state_in_native"]
    ]
    jumps = [event["state_jump_prev_next"] for event in unique_dropped_events if event["state_jump_prev_next"] is not None]
    gripper_motion = sum(1 for event in unique_dropped_events if event["dropped_during_gripper_motion"])
    counts_match = bool(episodes) and all(item["kept_count_matches_native"] for item in episodes)
    sequences_match = bool(episodes) and all(item["kept_state_sequence_matches_native"] for item in episodes)
    images_match = len(sample_checks) == len(episodes) and bool(episodes) and all(
        item["equal"] for item in sample_checks
    )
    reproduced = (
        counts_match and sequences_match and images_match
        and (len(episodes), len(states), total_kept, total_dropped, total_unique_dropped)
        == (51, 26127, 25541, 586, 94)
    )
    payload = {
        "schema": "jcheng.kic.image_dedup_audit.v2",
        "task": "KIC-20261208-G1.2",
        "raw_dataset": raw_root.name,
        "native_dataset": native_root.name,
        "video_files": {f"{camera}:{index}": path for (camera, index), path in video_files.items()},
        "camera_count": len(CAMERAS),
        "raw_frames": int(len(states)),
        "kept_frames": int(total_kept),
        "dropped_frames": int(total_dropped),
        "dropped_unique_state_frames": int(total_unique_dropped),
        "duplicate_camera_counts": total_duplicate_camera,
        "episodes": episodes,
        "sample_image_hash_checks": sample_checks,
        "sample_image_hash_match": images_match,
        "all_kept_counts_match": counts_match,
        "all_kept_state_sequences_match": sequences_match,
        "image_dedup_reproduced": reproduced,
        "temporal_loss": {
            "unique_dropped_events": len(unique_dropped_events),
            "unique_dropped_by_episode": {
                str(episode["episode"]): episode["dropped_unique_state"]
                for episode in episodes
                if episode["dropped_unique_state"]
            },
            "state_jump_p95": float(np.percentile(jumps, 95)) if jumps else None,
            "state_jump_max": float(max(jumps)) if jumps else None,
            "baseline_kept_step_median": float(
                np.median([episode["baseline_kept_step"] for episode in episodes if episode["baseline_kept_step"] is not None])
            )
            if episodes
            else None,
            "dropped_during_gripper_motion": int(gripper_motion),
            "total_temporal_compression_s": float(sum(episode["temporal_compression_s"] for episode in episodes)),
            "max_episode_compression_s": float(max((episode["temporal_compression_s"] for episode in episodes), default=0)),
            "note": (
                "Compression is the raw duration minus the native duration. State jumps are "
                "descriptive norms of six coordinates in radians and one in metres."
            ),
        },
        "interpretation": (
            "The importer's consecutive-frame duplicate-image rule was reproduced "
            "with the actual video frames. It explains the 586 dropped frames and "
            "the 94 unique-state drops. This is a lineage/temporal-dataset result, "
            "not a physical validation."
            if reproduced else
            "The reference counts, state sequences or sampled decoded pixels did not agree. "
            "Image-level reproduction is unverified."
        ),
        "limitations": [
            "cv2 decoding is used, while the importer used PyAV; the sampled native PNG hash match checks the decoded pixels.",
            "The source videos are compressed; hashes are of decoded pixels.",
            "A duplicate image can still contain a state change; the 94 unique-state drops are the relevant temporal-loss cases.",
        ],
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(out)
    print(
        json.dumps(
            {
                "raw": payload["raw_frames"],
                "kept": payload["kept_frames"],
                "dropped": payload["dropped_frames"],
                "unique_dropped": payload["dropped_unique_state_frames"],
                "counts_match": payload["all_kept_counts_match"],
                "states_match": payload["all_kept_state_sequences_match"],
                "image_match": payload["sample_image_hash_match"],
                "reproduced": payload["image_dedup_reproduced"],
            },
            indent=2,
        )
    )
    return 0 if reproduced else 1


if __name__ == "__main__":
    raise SystemExit(main())
