#!/usr/bin/env python3
"""Identify tray-placement episodes in a native dataset (read-only).

Heuristic: in the final frame of each episode, detect the green product and
check whether its centroid falls inside the fixed tray region of the top
camera. This is an image heuristic, not a ground-truth label; the dataset
metadata marks every episode `outcome: unknown`.

Offline only: reads local PNGs and JSONL; no ROS, no device.

Usage:
    python3 scripts/dtc_identify_tray_episodes.py \
      --dataset /path/to/dataset --out evidence/.../tray_episodes.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

# Fixed tray region in the 640x480 top view (derived from the recorded frames).
ROI = {"x": (200, 380), "y": (170, 300)}


def analyse(episode_dir: Path) -> dict:
    images = sorted((episode_dir / "images" / "top").glob("*.png"))
    if not images:
        return {"episode_id": episode_dir.name, "has_images": False}
    image = np.asarray(Image.open(images[-1]).convert("RGB")).astype(int)
    g, r, b = image[:, :, 1], image[:, :, 0], image[:, :, 2]
    green = (g > 90) & (g - r > 35) & (g - b > 25)
    count = int(green.sum())
    if count < 50:
        return {
            "episode_id": episode_dir.name,
            "has_images": True,
            "green_pixels": count,
            "product_in_tray_roi": False,
        }
    ys, xs = np.nonzero(green)
    cx, cy = float(xs.mean()), float(ys.mean())
    in_roi = ROI["x"][0] <= cx <= ROI["x"][1] and ROI["y"][0] <= cy <= ROI["y"][1]
    return {
        "episode_id": episode_dir.name,
        "has_images": True,
        "green_pixels": count,
        "centroid_px": [round(cx, 1), round(cy, 1)],
        "product_in_tray_roi": bool(in_roi),
        "final_frame": images[-1].name,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    root = Path(args.dataset)
    episodes = sorted((root / "episodes").iterdir())
    results = [analyse(path) for path in episodes if path.is_dir()]
    placed = [item for item in results if item.get("product_in_tray_roi")]
    payload = {
        "task": "DTC-20261206-G1",
        "workstream": "D-episode-identification",
        "offline_only": True,
        "hardware_access": False,
        "dataset": str(root),
        "roi_px": ROI,
        "episodes": len(results),
        "product_in_tray_roi": len(placed),
        "method": (
            "final-frame green-product centroid inside the fixed tray region; "
            "an image heuristic, not a ground-truth label"
        ),
        "caveat": (
            "metadata outcome is 'unknown' for every episode; this only shows "
            "the product visually ends in the tray region"
        ),
        "results": results,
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
