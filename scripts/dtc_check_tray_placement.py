#!/usr/bin/env python3
"""Check whether a dataset's episodes place the product in the white tray.

Read-only, offline. The white tray is detected in the first top-view frame; the
green product in the last. A large centroid distance means the product ends
somewhere other than the tray.

Usage:
    python3 scripts/dtc_check_tray_placement.py --dataset <root> --out report.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image

ROI = {"x": (470, 640), "y": (120, 330)}
# The tray is the white part; a distance below this would count as "in tray".
IN_TRAY_PX = 60.0


def masks(arr: np.ndarray):
    a = arr.astype(int)
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    mx, mn = a.max(2), a.min(2)
    white = (mx > 150) & ((mx - mn) < 35)
    green = (g > 90) & (g - r > 35) & (g - b > 25)
    return white, green


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    episodes = sorted((Path(args.dataset) / "episodes").iterdir())
    rows = []
    for ep in episodes:
        images = sorted((ep / "images" / "top").glob("*.png"))
        if not images:
            continue
        first = np.asarray(Image.open(images[0]).convert("RGB"))
        last = np.asarray(Image.open(images[-1]).convert("RGB"))
        white, _ = masks(first)
        _, green = masks(last)
        roi = np.zeros_like(white)
        roi[ROI["y"][0]:ROI["y"][1], ROI["x"][0]:ROI["x"][1]] = True
        white &= roi
        if white.sum() < 300 or green.sum() < 50:
            rows.append({"episode_id": ep.name, "detected": False})
            continue
        wy, wx = np.nonzero(white)
        gy, gx = np.nonzero(green)
        tray = (float(wx.mean()), float(wy.mean()))
        product = (float(gx.mean()), float(gy.mean()))
        dist = float(np.hypot(product[0] - tray[0], product[1] - tray[1]))
        rows.append(
            {
                "episode_id": ep.name,
                "detected": True,
                "tray_centroid_px": [round(tray[0], 1), round(tray[1], 1)],
                "product_centroid_px": [round(product[0], 1), round(product[1], 1)],
                "distance_px": round(dist, 1),
                "in_tray": dist <= IN_TRAY_PX,
            }
        )
    detected = [r for r in rows if r.get("detected")]
    in_tray = [r for r in detected if r.get("in_tray")]
    payload = {
        "task": "DTC-20261206-G1",
        "workstream": "D-tray-placement-check",
        "offline_only": True,
        "hardware_access": False,
        "dataset": args.dataset,
        "roi_px": ROI,
        "in_tray_threshold_px": IN_TRAY_PX,
        "episodes": len(rows),
        "detected": len(detected),
        "product_in_tray": len(in_tray),
        "method": "white tray centroid (first frame) vs green product centroid (last frame)",
        "caveat": "image heuristic; no ground-truth outcome labels",
        "results": rows,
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
