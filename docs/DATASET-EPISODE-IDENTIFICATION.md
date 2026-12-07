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
