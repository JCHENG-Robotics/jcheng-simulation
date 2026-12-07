#!/usr/bin/env python3
"""Generate data-driven DTC figures (matplotlib, offline).

These are diagrams from the measured dimensions and the recorded simulation
settle poses, NOT rendered Gazebo screenshots.
"""
from __future__ import annotations

import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
FIG = ROOT / "docs" / "figures"
EV = ROOT / "evidence" / "20261207_dtc"

# measured (m)
PLATE_L, PLATE_T, POCKET_L, POCKET_D = 0.160, 0.00912, 0.129, 0.00489
TRAY_L, TRAY_H = 0.128, 0.044
FLOOR = PLATE_T - POCKET_D  # 0.00423


def seating() -> None:
    center = json.loads((EV / "slot_drop_center.json").read_text())
    offset = json.loads((EV / "slot_drop_offset2mm.json").read_text())
    panels = [
        ("1) drop start", 0.050, "tray released above the pocket"),
        ("2) centered", center["tray_z_m"], "seats at the pocket floor (4.229 mm)"),
        ("3) +2 mm offset", offset["tray_z_m"], "blocked by the rim (6.715 mm)"),
    ]
    fig, axes = plt.subplots(1, 3, figsize=(13, 4), sharey=True)
    for ax, (title, bottom, note) in zip(axes, panels):
        ax.add_patch(Rectangle((-PLATE_L / 2, 0), PLATE_L, PLATE_T, fc="#cfcfcf", ec="k"))
        ax.add_patch(Rectangle((-POCKET_L / 2, FLOOR), POCKET_L, POCKET_D, fc="white", ec="k"))
        ax.add_patch(Rectangle((-TRAY_L / 2, bottom), TRAY_L, TRAY_H, fc="#9fd3c7", ec="#1f5f55"))
        ax.axhline(FLOOR, color="tab:red", ls="--", lw=1)
        ax.set_xlim(-0.09, 0.09)
        ax.set_ylim(-0.005, 0.10)
        ax.set_title(title)
        ax.set_xlabel("x along the slot (m)")
        ax.text(0.0, 0.093, note, ha="center", fontsize=8)
    axes[0].set_ylabel("z (m)")
    fig.suptitle(
        "Measured slot seating test (cross-section): plate 9.12 mm, pocket 129x4.89 mm, tray 128x44 mm",
        fontsize=10,
    )
    fig.tight_layout()
    fig.savefig(FIG / "slot_seating.png", dpi=140)
    plt.close(fig)


def sim_to_real() -> None:
    data = json.loads((EV / "sim_to_real_ep0016.json").read_text())
    joints = list(data["per_joint"])
    mae = [data["per_joint"][j]["mae_rad"] for j in joints]
    mx = [data["per_joint"][j]["max_rad"] for j in joints]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 4))
    x = range(len(joints))
    ax1.bar([i - 0.2 for i in x], mae, width=0.4, label="MAE")
    ax1.bar([i + 0.2 for i in x], mx, width=0.4, label="max")
    ax1.set_xticks(list(x))
    ax1.set_xticklabels(joints)
    ax1.set_ylabel("rad")
    ax1.set_title("Simulated vs recorded tracking error (ep_0016)")
    ax1.legend()

    # recorded commanded trajectory (downsampled)
    from pyarrow import parquet  # not used; dataset is native frames jsonl

    root = Path(
        "/home/jerichocheng/datasets/jcheng-native/own-real-piper_x-20261129-000004"
    )
    frames = (root / "episodes" / "ep_0016" / "frames.jsonl").read_text().splitlines()
    times, states = [], []
    for line in frames[::15]:
        frame = json.loads(line)
        times.append(int(frame["t_ns"]) / 1e9)
        states.append(frame["observation"]["state"][:6])
    t0 = times[0]
    for index in range(6):
        ax2.plot([t - t0 for t in times], [s[index] for s in states], label=f"joint{index+1}")
    ax2.set_xlabel("recorded time (s)")
    ax2.set_ylabel("rad")
    ax2.set_title("Recorded trajectory used as the goal (ep_0016, 10 Hz)")
    ax2.legend(ncol=3, fontsize=8)
    fig.suptitle("Sim-to-real tracking consistency — not task success", fontsize=10)
    fig.tight_layout()
    fig.savefig(FIG / "sim_to_real.png", dpi=140)
    plt.close(fig)


def cell_layout() -> None:
    # table 730 x 500 mm, base back edge flush with the rear edge, base depth 98.5 mm
    fig, ax = plt.subplots(figsize=(9, 6))
    ax.add_patch(Rectangle((0, 0), 0.730, 0.500, fc="#f6efe3", ec="k"))
    base_y0 = 0.0
    base_depth = 0.0985
    ax.add_patch(Rectangle((0.365 - 0.040, base_y0), 0.080, base_depth, fc="#333333"))
    slot_y = 0.0585 + 0.18568  # base origin + slot x; same central axis
    ax.add_patch(Rectangle((0.365 - 0.0645, slot_y - 0.0435), 0.129, 0.087, fc="#bfe3d0", ec="#1f5f55"))
    ax.add_patch(Rectangle((0.365 - 0.064, slot_y - 0.043), 0.128, 0.086, fill=False, ec="tab:red", ls="--"))
    ax.annotate("base (back edge flush)", (0.365, base_depth), ha="center", va="bottom", fontsize=8)
    ax.annotate("slot 129x87 + tray 128x86", (0.365, slot_y + 0.04), ha="center", fontsize=8)
    ax.set_xlim(-0.02, 0.75)
    ax.set_ylim(-0.02, 0.52)
    ax.set_aspect("equal")
    ax.set_xlabel("table x (m)")
    ax.set_ylabel("table y (m)")
    ax.set_title("Measured cell layout: table 730x500 mm, base flush at the rear edge")
    fig.tight_layout()
    fig.savefig(FIG / "cell_layout.png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    FIG.mkdir(parents=True, exist_ok=True)
    seating()
    sim_to_real()
    cell_layout()
    print("wrote", *(str(p) for p in sorted(FIG.glob("*.png"))))
