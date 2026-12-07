# DTC-20261206-G1 — Field Measurement Request

You are at the robot. These are the **static measurements** that turn the
Piper X Gazebo model from "geometrically plausible" into "calibrated enough to
study contact". Everything here can be done **without moving the robot**.

> Do not enable, reset, jog or run the robot for any item below. If a
> measurement requires motion, stop and leave it for a separately authorized
> session.

---

## Priority 1 — needed for grasp/contact (blocks C2–C5)

| # | Measurement | Method | Unit | Notes |
|---|---|---|---|---|
| 1 | Gripper finger stroke (fully open → fully closed, tip-to-tip) | caliper/ruler with the arm unpowered | mm | three repeats |
| 2 | Finger pad dimensions (L × W × thickness) | caliper | mm | photo with a ruler is enough |
| 3 | Finger pad material | label/photo | — | rubber / silicone / metal / 3D-print |
| 4 | Tray outer L × W × H and wall thickness | caliper/tape | mm | outer dimensions |
| 5 | Tray mass, empty and with nominal contents | kitchen/robot scale | g | two values |
| 6 | Tray material | label/photo | — | plastic / wood / metal |
| 7 | Insertion slot: opening width × depth, entry chamfer | caliper + photo | mm | measure the narrowest point |
| 8 | Slot pose relative to the robot base | tape/caliper from a marked base datum | mm, deg | one clear photo with the tape |

If the tray/slot used in the recorded dataset is not present, say so and
measure whatever fixture is actually available. **Unknown is a valid answer.**

## Priority 2 — needed for insert/place and vision

| # | Measurement | Method | Unit |
|---|---|---|---|
| 9 | Table height and usable area | tape | mm |
| 10 | Robot base mounting pose on the table | tape/photo | mm, deg |
| 11 | Camera model and resolution | label | text |
| 12 | Camera intrinsics file (or a checkerboard capture) | existing calibration file | file path |
| 13 | Camera mounting pose relative to the base | tape/photo | mm, deg |
| 14 | Depth scale / units from the depth stream | existing capture metadata | text |

## Priority 3 — optional confirmation

| # | Measurement | Method | Unit |
|---|---|---|---|
| 15 | `joint6` real upper limit (firmware 2.967 vs soft 2.880 rad) | read-only firmware/bus report, no motion | rad |
| 16 | Link masses (weigh each link if removable) | scale | kg |
| 17 | Gripper pad static friction (pull a known mass with the pads closed by hand) | spring scale | N |

## How to report

Reply with a table of `# | value | unit | how measured | date`, plus photos for
items 2, 3, 7, 8 and 10. Anything you cannot measure: write `UNKNOWN` with the
reason — that is recorded as `UNKNOWN` in
`ros2_ws/src/jcheng_simulation_robots/robots/piper_x/physical_parameters.yaml`
and it will not be guessed.

## What these unlock

- Items 1–8 → a real finger/tray contact model and a grasp/lift test (C2–C3).
- Items 7–8 → tray insertion geometry and clearance (C5).
- Items 9–14 → placement error and sim-to-real trajectory comparison (C4, D).
- Item 15 → removes a known conservative limit discrepancy.

Until these arrive, the simulation can only validate physics *plausibility*
(gravity, collision, drop/rest), not task-relevant contact accuracy.

---

## Response received — 2026-12-07

Recorded in `physical_parameters.yaml` as `MEASURED`:

| # | Value | Recorded field |
|---|---|---|
| 1 | 103.08 mm | `gripper_opening.measured_stroke` (model max 100 mm → +3.08 mm) |
| 2 | 20.85 × 55.25 mm | `finger_contact_geometry` (thickness still UNKNOWN) |
| 3 | 3D-printed plastic | `finger_contact_material` (friction still UNKNOWN) |
| 4 | 128 × 86 × 44 mm, wall 5.6 mm | `tray_dimensions` |
| 5 | 69 g | `tray_mass.empty_kg` |
| 6 | 3D-printed plastic | `tray_contact_material` (friction still UNKNOWN) |
| 7 | 87 mm / 4.89 mm depth / none | `insertion_fixture.opening_width_m`, `depth_m`, `chamfer` (clearance UNKNOWN) |
| 8 | 145.68 mm | `...distance_m`, frame "base front-edge centre", axis "+x forward"; derived slot_x = 0.18568 m |

### Clarifications resolved (2026-12-07)

1. ~~145.68 mm datum/axis~~ → base **front-edge centre**, **+x forward**;
   base-edge offset 0.04 m is DERIVED from the pinned base_link mesh bbox, so the
   slot sits at **x = 0.18568 m** in base_link, y = 0.
2. ~~69 g loaded?~~ → **empty tray**; loaded mass remains UNKNOWN.
3. ~~44 mm inner or outer?~~ → **outer height including the wall**.
4. ~~Pad thickness~~ → **2.68 mm**; corner radius remains UNKNOWN.
5. ~~Filament~~ → **PETG-HF**.

### Resolved in the second round (2026-12-07)

- Radial clearance **1 mm**
- Fixture plate **internal depth 4.89 mm, overall thickness 9.12 mm**
- Finger corners **sharp** (radius 0)
- Table height **749 mm**; base mounted **perpendicular to the table edge**
- Cameras: existing 2026-11-30 calibration reused — top K/D/T_cell_cam,
  wrist Orbbec Gemini 305 K/D + TSAI hand-eye, depth multiplier 0.8446

### Third round (2026-12-07)

- The 9.12 / 4.89 mm plate is confirmed as the **insertion fixture**.
- The **robot base plate is 13 mm** (earlier 9.12 mm was a mix-up).
- Table usable area **730 × 500 mm**; base back edge **flush** with the table edge.

### Fourth round (2026-12-07)

- Base and slot share **one central axis** → lateral offset 0 confirmed.
- Friction: no numeric PETG-on-PETG value found publicly. Recorded as a
  **LITERATURE sensitivity range 0.2–0.4** (PETG on steel dry ≈0.5, lubricated
  ≈0.2), not as a measured value.

### Still open

- A pull/slide test to replace the literature friction range.
- The fixture's own frame (if a separate transform is needed).

### What was verified with these values

The generated tray model (compound 5-collision shell, 69 g) spawns and settles
on the ground at z = 0 with its measured mass
(`evidence/20261207_dtc/tray_contact.json`, `PASS_TRAY_GEOMETRY_CONTACT`).
That is a geometry/mass/physics check — **not** a grasp or insertion.

### Tray identity conflict — RESOLVED (option 2)

`tray_pose_20261202` labels a **white 128 × 86 mm** tray at a **17 mm** plane
height. Your caliper tray is 128 × 86 × **44 mm**, 69 g. Length/width match;
height does not.

Confirmed: **44 mm outer height; 17 mm is the inner/top-face height**. The
white tray in `tray_pose_20261202` is the 44 mm tray; `dtc_tray.sdf` is
consistent with it.

### One more geometry check (2026-12-07)

The numbers are mutually inconsistent for a single insertion pair: a 128 × 86 mm
tray cannot enter an 87 mm opening, and an 86 mm wide plate cannot carry an
87 mm opening across its width. Please confirm which object actually goes into
the 87 mm slot (the small grid tray from 1127-20?), or re-measure the plate's
external size and the opening direction.
