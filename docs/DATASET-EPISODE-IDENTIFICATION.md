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

## Discrepancy to resolve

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
