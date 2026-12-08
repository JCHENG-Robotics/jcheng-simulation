# DTC-CRM-20261208-G1 — Parameter Clarification Request

Only the information that is still **missing or ambiguous** is listed. Everything
already confirmed is in
`ros2_ws/src/jcheng_simulation_robots/robots/piper_x/physical_parameters.yaml`
(`crm_audit`).

## Critical (blocks C2/C3)

### 1. Finger stroke semantics — `PARAM-GRIP-STROKE`

Recorded: **103.08 mm** at full open, robot unpowered. The URDF models one
prismatic `gripper` joint (0-100 mm) plus two mimic fingers.

Please confirm what 103.08 mm measures:

- A. tip-to-tip **inner** gap at full open
- B. tip-to-tip **outer** width of the two fingers
- C. **total travel** of one finger
- D. something else (describe)

Why it matters: if A, the model limit 100 mm is 3.1 mm conservative and can be
widened. If B or C, the model is already correct and widening it would be wrong.
Until confirmed the model stays at 100 mm and the recorded value is
`AMBIGUOUS`.

### 2. PETG-on-PETG friction — `PARAM-PAD-FRICTION`, `PARAM-TRAY-FRICTION`

No numeric PETG-on-PETG value was found. Current: literature range **0.2-0.4**
(PETG-on-steel 0.2-0.5). A single pull/slide test on the real pad and tray would
replace the sweep.

Acceptable source: a spring-scale pull on the pad against the tray, or vendor
data for the exact filament and surface finish.

## Important (affects C5 success criteria)

### 3. Contact stiffness / damping — `PARAM-CONTACT-STIFFNESS`

Engine defaults are in use and are not calibrated. Either provide a measured
value or accept a declared assumption (default Bullet/MuJoCo values) for
model-conditional results.

### 4. Loaded tray mass — `PARAM-TRAY-MASS`

69 g is confirmed **empty**. Only needed if a loaded-tray C4/C5 is required;
otherwise the task is empty-tray only.

## Optional (does not block the pocket geometry)

### 5. Plate outer envelope — `PARAM-PLATE-ENVELOPE`

160 x 125 mm is ASSUMED. The 129 x 87 pocket, 4.89 mm depth and 9.12 mm
thickness are confirmed and unaffected.

### 6. Measured radial clearance

0.5 mm per side is derived from 87 - 86. A caliper check of the narrowest
opening would confirm it.

## Experiment assumptions used until answers arrive

- Model gripper limit: 100 mm (unchanged).
- Friction: sensitivity sweep 0.2 / 0.3 / 0.4; no single value claimed.
- Contact stiffness/damping: engine defaults, declared.
- Tray: empty, 69 g.
- Results are labeled **MODEL-CONDITIONAL**.

## What the C2–C5 runs already settled (2026-12-08)

Added after the MuJoCo contact runs (`docs/DTC-CRM-C2-C5-CONTACT-EVIDENCE.md`):

- **Grasp geometry is not the blocker.** Pinching the 86 mm walls gives contact
  in every trial (16 pairs) and a 116 mm lift in 5 of 6 cases, so the grasp axis
  and tray orientation are right.
- **Alignment is the blocker.** The measured 129 × 87 mm opening with 0.5 mm per
  side admits at most **0.4 mm** lateral error (0.4 mm enters, 0.5 mm jams); the
  modelled grasp carries the tray with **7.1 mm** error, so insertion fails on
  the rim. Across 27 friction/closure/mass combinations the best arrival error
  was 4.98 mm, so this is not one unlucky parameter guess.
- **Arm corrections do not fix it.** Moving the arm by −3 mm moved the tray by
  0.005 mm: the tray slides inside the pinch. Recovery needs in-hand pose
  feedback or a self-aligning grasp, not a better trajectory.
- **The pad contact surface is a model limitation.** Contact happens through two
  small boxes per finger, not over the measured 55.25 × 20.85 mm pad face. This
  is recorded as `PARAM-PAD-CONTACT-GEOM`; it probably exaggerates slip.

Still needed from you, in priority order:

1. **Finger stroke semantics** (§1) — without it the closure command cannot be
   turned into a grip force, and the closure sweep in §5.4 shows the grasp is
   very sensitive to it.
2. **PETG-on-PETG friction** (§2) — one pull test replaces the 0.2–0.4 sweep.
3. **Tray corner radius / chamfer** — decides whether a lead-in can absorb the
   alignment error that the grasp currently leaves.
4. **Plate envelope and pickup offset** — the pickup point must be at least
   134 mm from the slot centre for a 160 mm plate; please confirm the real
   fixture size and the intended pickup pose.
