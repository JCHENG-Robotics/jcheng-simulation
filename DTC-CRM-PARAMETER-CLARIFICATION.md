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
