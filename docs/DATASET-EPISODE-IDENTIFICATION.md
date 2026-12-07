# Dataset identification — tray vs fixture (DTC-20261206-G1)

Offline, read-only. No ROS, no device, no robot motion.

## Correction (2026-12-07)

An earlier revision of this document treated the **black part in the
`own-real-piper_x-20261129-000004` top view** as the tray. The user confirmed
that it is **not** the tray. That claim is withdrawn and its script/evidence
were removed rather than kept as a misleading result.

## What the other dataset shows

`~/datasets/tray_pose_20261202` is a labelled tray-pose dataset:

- `data.yaml`: one class, `0: tray`, with a 4-corner keypoint shape.
- `labels.jsonl`: 90 labelled samples, each with `length_m: 0.128`,
  `width_m: 0.086`, `height_m: 0.017`, a 3-D centre, four corners, yaw and
  quality gates (edge rms ≤ 2 mm, reprojection ≤ 1.5 px).
- The review sheets show the tray as the **white/light rectangular object** on
  the wooden table, not the black part in front of the robot base.

So the dataset-derived tray identity is the **white 128 × 86 mm part**.

## Resolved (2026-12-07)

The user confirmed option 2: **17 mm is the inner/top-face height** measured by
the pose dataset; **44 mm is the true outer height**. The tray is one part
(128 × 86 × 44 mm, 5.6 mm wall, 69 g, PETG-HF), and `dtc_tray.sdf` is consistent
with the labelled tray.

The historical discrepancy table below is kept for traceability.

## Original discrepancy (resolved)

| Source | Length | Width | Height | Mass |
|---|---|---|---|---|
| `tray_pose_20261202` labels | 128 mm | 86 mm | **17 mm** (plane height) | — |
| user caliper, 2026-12-07 | 128 mm | 86 mm | **44 mm** (outer, wall 5.6) | 69 g |

Length and width agree exactly. The height does not: 17 mm is the fitted plane
height of the white tray, while the user measured a 44 mm outer height. These
are likely **two different parts** (a shallow white tray vs a taller black
tray), or the 17 mm is a top-face height while 44 mm is the full outer height.

This must be resolved before the tray geometry is used for contact work. The
current `dtc_tray.sdf` uses the user's 44 mm / 69 g values and is therefore
**not yet confirmed as the tray in `tray_pose_20261202`**.

## Consequence

- Do not claim a tray-task episode was identified in `own-real-piper_x`.
- Do not use the 44 mm tray model as the tray of the pose dataset until the
  height discrepancy is resolved.
- The black part in the `own-real` images is a fixture/base element, not the
  tray; its role is still to be confirmed.

## Result: the own-real episodes do not place into the tray

`scripts/dtc_check_tray_placement.py` detects the white tray in the first frame
and the green product in the last frame of every episode.

`evidence/20261207_dtc/tray_placement_check.json`:

- episodes: **51**, tray and product detected in **51 / 51**
- tray centroid: **(555, 229) px** in every episode (fixed in the top view)
- product final centroid: ~**(310, 230) px**, distance **242–248 px**
- episodes with the product in the tray region: **0 / 51**

So the `own-real-piper_x` recordings are a different task (products end at the
black fixture near the base), and the white tray is present in the scene but is
not the placement target.

## Consequence for sim-to-real

- There is **no tray-placement joint trajectory** in the available recordings.
- `tray_pose_20261202` provides tray images and poses only, not joint states.
- A sim-to-real tray comparison is therefore **BLOCKED** until a recording is
  made whose product actually ends in the tray (or an episode is confirmed to
  target the tray by other evidence).
- The 44 mm / 69 g tray model remains valid as the tray geometry; the label
  height of 17 mm is the inner face, confirmed by the user.

---

# 1127-20 (external drive) — per-episode insertion frames

Dataset: `/media/.../PiPER-ums-piper-real-machine/datasets/1127-20`
(LeRobot v3, 30 fps, 20 episodes, task `整理桌面`).

## Method

`scripts/dtc_ums1127_events.py` reads `observation.state[6]` (gripper servo
degrees; the channel is **inverted** relative to the physical view: ~0.2 =
fingers open, high = closed) and detects run transitions:

- **grasp** = low→high (fingers close on the tray)
- **release** = high→low (tray is placed)

The **last release frame** is the insertion/placement candidate.
Evidence: `evidence/20261207_dtc/ums1127_20_events.json`.

## Result

| ep | grasp | release (candidate) |
|---|---|---|
| 0 | 108 | 380 |
| 1 | 84 | 393 |
| 2 | 89 | 387 |
| 3 | 81 | 442 |
| 4 | 84 | 396 |
| 5 | 113 | 413 |
| 6 | 78 | 365 |
| 7 | 117 | 455 |
| 8 | 120 | 535 |
| 9 | 72 | 399 |
| 10 | 110 | 358 |
| 11 | 102 | 400 |
| 12 | 123 | 398 |
| 13 | 108 | 404 |
| 14 | 101 | 416 |
| 15 | 85 | 385 |
| 16 | 66 | 347 |
| 17 | 72 | 300 |
| 18 | 99 | 405 |
| 19 | 78 | 346 |

20/20 episodes have exactly one grasp and one release. A review mosaic at the
release frames shows the grid tray held directly over the black slot in a
subset (for example ep2, ep3, ep4, ep6, ep8, ep11–ep14, ep16–ep19) and away
from the slot in others.

## Caveat

The release frame is the **placement moment**, not a certified "tray fully
seated in slot" label. Certifying insertion depth needs the slot geometry or a
per-frame annotation. The mosaic is a review aid, not ground truth.

## Release-pose clustering (slot station identified without pixels)

Because the slot's pixel location is ambiguous in the top view, the release
frames were classified by joint pose instead. All 20 releases share one target:

- median release pose (deg): `[1.34, -4.61, 1.79, 84.42, 0.00, 0.83]`
- per-episode RMS about that median: **1.18–8.34°**

The tight cluster means every episode releases the tray at the **same physical
station**, i.e. the release frame is the insertion frame for all 20. The
residual 1–8° spread is approach repeatability, not a different target.

This upgrades the earlier "candidate" to: **release frame = insertion station
(pose-cluster evidence)**. It still does **not** prove how deep the tray seats,
which needs the slot geometry or a positive frame annotation.
