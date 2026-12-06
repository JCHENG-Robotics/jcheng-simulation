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
