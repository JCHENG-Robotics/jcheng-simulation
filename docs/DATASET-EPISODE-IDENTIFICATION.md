# Dataset episode identification — tray placement (DTC-20261206-G1)

Offline, read-only. No ROS, no device, no robot motion.

## Question

Which episodes in `own-real-piper_x-20261129-000004` contain the tray task that
matches the measured fixture (87 mm opening, 4.89 mm internal depth)?

## What the metadata says

All 51 episodes have `task: 商品整理` and `outcome: unknown`; there are no
per-episode labels. The metadata alone cannot identify a tray-specific episode.

## What the images show

Sampled top-view frames (ep_0000, ep_0002, ep_0016, ep_0022, ep_0039) show the
same cell: wooden table, the black 3D-printed tray in front of the base, and a
green product being handled. The final frames of ep_0016 and ep_0022 show the
product seated in the tray with the gripper open.

## Quantitative check

`scripts/dtc_identify_tray_episodes.py` detects the green product in each
episode's final frame and checks whether its centroid is inside the fixed tray
region of the top camera (x 200–380, y 170–300 px).

Result (`evidence/20261207_dtc/tray_episodes.json`):

- episodes analysed: **51**
- final-frame product inside the tray region: **51 / 51**
- centroid range: x ≈ 302–313 px, y ≈ 226–233 px

So the whole dataset is a repeated "pick the product and put it in the tray"
task; there is no single tray episode to isolate. The variation is in the
approach, not the task.

## Consequence for sim-to-real

- Use any episode as a **trajectory-tracking reference**; `ep_0016` (520 frames,
  product clearly seated) is the proposed default.
- This is an image heuristic, not a ground-truth success label. `outcome` stays
  `unknown`; nothing here proves task success or contact quality.
- The comparison must be framed as recorded-joint-state vs simulated-joint-state
  consistency, not as task replay.

## Caveats

- The ROI is derived from these frames; a re-mounted top camera invalidates it.
- Green detection depends on the product colour; a different product color
  would need a new detector.
- All 51 episodes sharing an endpoint does not mean all succeeded physically;
  only that the product is visually in the tray region at the end.
