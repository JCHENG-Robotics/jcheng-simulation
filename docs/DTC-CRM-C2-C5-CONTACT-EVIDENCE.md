# DTC-CRM C2–C5 contact evidence (offline, MuJoCo)

Task: DTC-CRM-20261208-G1 · Workstreams C2 (gripper–object contact), C3 (grasp /
lift / hold / release), C4 (transport / placement), C5 (alignment / insertion).

Status: **C2 PASS, C3 PASS (with declared limits), C4 FAIL, C5 FAIL.**
REAL-ROBOT SAFETY VERIFIED = NO · FUNCTIONAL SAFETY CERTIFIED = NO ·
DEPLOYMENT READY = NO. Everything below is simulation on the offline 5090
workstation; no device was opened and no real motion occurred.

## 1. Why contact evidence comes from MuJoCo, not Gazebo

The Gazebo Sim 8.15.0 build used by this workspace loads the
`gz::sim::systems::Contact` plugin but publishes nothing on
`/world/<world>/contacts`: `ros2 topic info` reports **"No publishers"** both in
`dtc_crm_lab.sdf` and in a minimal dartsim world (/tmp/contact_test.sdf) that
drops a probe body onto the ground. The ROS-side bridge is therefore not at
fault; the contact system does not emit in this build.

MuJoCo exposes contacts natively (`MjData.contact`, `mj_contactForce`,
`contact.dist`), so C2–C5 evidence is recorded there. The Gazebo attempt is kept
as `evidence/20261208_crm/gazebo_c2c3_no_contact.json`: all six action steps
succeed, 0 contact events arrive, and the tray is not lifted. This is a single-engine
result: **no Gazebo↔MuJoCo agreement is claimed** (§6).

## 2. Setup

| Item | Value | Provenance |
|---|---|---|
| Robot | `piper_x_gripper.xml`, 7 position actuators (6 arm + 1 gripper) | checked-in model |
| Tray | 128 × 86 × 44 mm, wall 5.6 mm, 69 g | **measured** on site |
| Slot opening | 129 × 87 mm, pocket depth 4.89 mm | **measured** |
| Plate thickness | 9.12 mm → pocket floor 4.23 mm above the plate bottom | **measured** |
| Plate envelope | 160 × 125 mm | **ASSUMED** (PARAM-PLATE-ENVELOPE) |
| Friction | swept 0.20 / 0.30 / 0.40 on **both** pads and tray | PETG-HF 0.30 is **literature only** |
| Finger stroke / grip force | gripper slide command only | **PARAM-GRIP-STROKE UNKNOWN** |
| Tool | straight down, `joint6 = 0` → fingers close across y, tray 128 mm axis along x | IK branch on the repo kinematics |
| Pick point | x = 0.34 m (see §2.1) | synthetic |
| Slot centre | x = 0.18568 m | measured layout |

The MuJoCo model and `jcheng_system_core.kinematics` agree on the tool pose for
every waypoint used here (TCP x/z identical to <0.1 mm), so the waypoints are not
a source of offset.

Sweeping friction on the pads only, or the tray only, is meaningless in MuJoCo
because equal-priority contacts take the element-wise max of the two friction
values; a 1.0 pad would mask every tray value.

### 2.1 Two harness corrections that changed the results

1. **Pick point 0.30 → 0.34 m.** With the ASSUMED 160 × 125 plate centred at
   0.18568 m, the plate's far rim reaches 0.26568 m and a tray at 0.30 m (near
   edge 0.236 m) overlaps it. The first run showed it plainly: lift =
   6 × 10⁻⁵ m, tray-plate contact in every sample, no transport. Moving the pick
   point 40 mm out fixed it. This also constrains the field pickup pose: with
   that plate envelope the tray centre must be ≥134 mm from the slot centre.
2. **Phase transitions now settle.** Each positioning phase runs until the arm
   joints are within 5 mrad of the command. Before that, the gripper was closing
   500 steps after a large move while the arm was still ~4.5 mm short, so the
   grasp started off-centre. Vertical hold slip fell from 1.11 mm to 0.50 mm once
   this was fixed. All numbers below are post-fix.

## 3. C2 — instrumented contact

All six sweeps produced **16 gripper–tray contact pairs** once the gripper closed,
with recorded normal force and penetration.

| friction | close cmd | pairs | peak F (close) | penetration | gripper qpos after close |
|---|---|---|---|---|---|
| 0.20 | 0.00 | 16 | 1.75 N | −3.16 mm | 0.0548 m |
| 0.20 | 0.04 | 16 | 0.55 N | −1.21 mm | 0.0561 m |
| 0.30 | 0.00 | 16 | 1.76 N | −3.16 mm | 0.0548 m |
| 0.30 | 0.04 | 16 | 0.55 N | −1.21 mm | 0.0561 m |
| 0.40 | 0.00 | 16 | 1.76 N | −3.16 mm | 0.0548 m |
| 0.40 | 0.04 | 16 | 0.55 N | −1.21 mm | 0.0561 m |

C2 verdict: **CONTACT_DETECTED**. Two honest caveats:

- The contacts are on the finger-pad collision boxes pinching the 86 mm walls.
  Nothing here validates the pad *material* model.
- Penetration of 1.2–3.2 mm is large. It comes from commanding closure past the
  measured 86 mm gap with rigid boxes at 200 N/m and a 20 N force limit. It is
  evidence of contact, not of a calibrated squeeze.

## 4. C3 — grasp, lift, hold, release

| friction | close cmd | outcome | lift | hold slip (0.5 s) | peak F (lift) |
|---|---|---|---|---|---|
| 0.20 | 0.00 | LIFTED | 116.3 mm | 0.49 mm | 2.93 N |
| 0.20 | 0.04 | **CONTACT_NO_LIFT** | 0.05 mm | — | 1.93 N |
| 0.30 | 0.00 | LIFTED | 116.7 mm | 0.50 mm | 3.53 N |
| 0.30 | 0.04 | LIFTED | 108.3 mm | 0.53 mm | 2.56 N |
| 0.40 | 0.00 | LIFTED | 116.9 mm | 0.50 mm | 3.83 N |
| 0.40 | 0.04 | LIFTED | 113.9 mm | 0.51 mm | 3.06 N |

C3 verdict: **LIFTED in 5 of 6 cases**; failure class `INSUFFICIENT_GRIP_FORCE`
at the lowest friction with partial closure. Release returns the tray to rest in
every case.

Figures: `figures/crm_c2c3_00_start.png` … `crm_c2c3_05_released.png`
(`03_closed` shows the pads on the walls, `04_lifted` shows the tray clear of the
floor).

What this does **not** establish: grip force in newtons at the pad, whether the
real fingers would crush the 0.5 mm PETG wall, or any friction value — the sweep
brackets an assumed parameter, it does not measure one.

## 5. C4 / C5 — transport and insertion

Sequence: pick at x = 0.34, lift to TCP z = 0.14, carry 154 mm to above the slot,
probe at PRE_INSERTION, bounded x correction, descend, verify, release, retreat.

### 5.1 C4 transport: FAIL

| Metric | Value |
|---|---|
| lift | 116.7 mm |
| tray position error over the slot | **7.12 mm** |
| hold drift (0.5 s, horizontal) | 1.20 mm |
| tilt at hold | ~0° |

The tray arrives 7.1 mm short in x. The grip is stable vertically (0.5 mm over
the lift) but the tray creeps in x as the arm carries it, so transport is the
first failing stage. Class: `TRANSPORT_ERROR`.

### 5.2 C5 insertion: FAIL

| Metric | Value |
|---|---|
| error at PRE_INSERTION | 3.42 mm (x) |
| bounded correction applied | −3 mm (grid limit) |
| error after correction | 3.42 mm (**unchanged**) |
| rim contact before seating | **yes** |
| final tray bottom | 6.67 mm vs 4.23 mm pocket floor → **2.45 mm high** |
| final lateral error | 5.94 mm |
| final tilt | 2.28° |
| seated | **no** |

Failure class: `TRANSPORT_ERROR` → `INSERTION_MISALIGNED`, with rim contact as
the mechanical signature; the tray is left resting on the rim
(`figures/crm_c5_09_verification.png`, `crm_c5_10_release.png`).

The bounded recovery was **ineffective and is reported as such**: shifting the
arm target by −3 mm changed the tray error by 0.005 mm. At this scale the tray's
position is decoupled from the arm — it slides inside the pinch — so correcting
the arm does not correct the tray. Recovery needs in-hand pose feedback or a
rigid/self-aligning grasp, not a larger arm offset.

### 5.3 What alignment the 0.5 mm clearance actually needs

Because the grasp noise masks the geometry, the descent was repeated
kinematically (tray pose written each step, no gripper) as a pure tolerance
probe. A jam is declared when tray-plate contact exceeds 2 N; jammed attempts are
not released into a penetrated pose.

| lateral offset | 0.00 | 0.20 | 0.25 | 0.30 | 0.40 | 0.50 | 0.75 | 1.00 mm |
|---|---|---|---|---|---|---|---|---|
| x axis enters | yes | yes | yes | yes | yes | **no** | no | no |
| y axis enters | yes | yes | yes | yes | yes | **no** | no | no |

Measured requirement: lateral alignment **≤ 0.40 mm, jams at 0.50 mm** in both
axes — the measured 0.5 mm per side with sharp tray corners. Against that, the
7.12 mm transport error is **18× the tolerance**.

The tray's corner radius / chamfer is UNKNOWN in the parameter registry, so no
chamfer was modelled and no "lead-in helps" claim is made. The probe is
quasi-static and geometric; it is not a dynamic insertion result.

### 5.4 Can any closure carry the tray accurately?

Same pick → lift → carry, at five closures. The arrival error is the tray's
distance from the slot centre.

| close cmd | gripper qpos after close | arrival error | meets 0.25 mm | peak grip force |
|---|---|---|---|---|
| 0.00 (full) | 0.0548 m | 7.12 mm | no | 3.53 N |
| 0.02 | 0.0553 m | 13.57 mm | no | 3.16 N |
| 0.04 | 0.0561 m | 60.40 mm | no | 3.81 N |
| 0.045 | 0.0564 m | 170.53 mm (dropped) | no | 2.41 N |
| 0.05 | 0.0567 m | 155.18 mm (dropped) | no | 2.23 N |

Only full closure holds the tray, and even then it arrives 7 mm off. Partial
closure loses the grasp entirely (60–170 mm means the tray fell and ended on the
floor or stayed behind). **No closure of this pad geometry meets the 0.4 mm
requirement.**

This is a property of the MuJoCo model's pad collision primitives (two thin
13.5 × 10 × 1.5 mm boxes per finger, pinching the wall tops) together with an
uncalibrated closure — not a verdict on the real gripper, which has PETG-HF pads
and a stroke that is still unmeasured.

### 5.5 Parameter sensitivity: does the negative result survive the open box?

27 carry scenarios over friction {0.20, 0.30, 0.40} × closure {0.00, 0.02, 0.04}
× tray mass {0.069, 0.120, 0.200 kg}, plus 15 clearance probes
(`evidence/20261208_crm/sensitivity.json`).

| Metric | Value |
|---|---|
| scenarios | 27 |
| grasp retained (transport error < 20 mm) | 7 |
| scenarios meeting 0.4 mm alignment | **0** |
| best transport error | 4.98 mm (friction 0.40, 69 g, full close) |
| median transport error | 10.95 mm |
| clearance: passes at 0.40 mm | 3 / 3 friction values |
| clearance: jams at 0.50 mm | 3 / 3 friction values |

Two conclusions that hold across the whole box:

- **Alignment never comes close.** Even the best point of the open parameter box
  is 4.98 mm off — 12× the 0.4 mm the slot allows. Partial closure and heavier
  trays only make it worse, up to losing the grasp.
- **The clearance threshold is friction-independent** (0.4 passes, 0.5 jams at
  every friction), as expected for a quasi-static geometric probe. The threshold
  is set by the measured 0.5 mm/side clearance, not by friction.

Caveat: none of these parameter values is known to be the real one, and the pad
contact surface is a model limitation (§2, PARAM-PAD-CONTACT-GEOM). The ensemble
brackets the open parameters; it does not measure them.

## 6. Cross-engine status: one paired scenario, and the engines disagree

The same pick/lift sequence was run in Gazebo on the same joint6 = 0 branch, same
pick point (0.34 m), same measured tray. All six action steps returned success in
Gazebo.

| | Gazebo (bullet-featherstone) | MuJoCo 3.17 |
|---|---|---|
| contact events | none published (system defect, §1) | 16 pairs |
| tray after close | pushed to y = +11.8 mm, z = +1.3 mm | held at (0.340, 0.000, 0.000) |
| tray after lift | **flung to (0.576, −0.184, 0.000)** | lifted 116.7 mm |
| lift | −1.3 mm | 116.7 mm |
| outcome | `C2_NO_CONTACT_C3_GRASP_FAILED` | `C2_CONTACT_DETECTED_C3_LIFTED` |

Evidence: `evidence/20261208_crm/gazebo_c2c3_joint6zero.json`,
`evidence/20261208_crm/mujoco_c2c3.json`.

So the engines disagree on the central question of C3. **Neither is declared
correct.** The candidates, in the order they can be checked:

1. **Collision geometry differs.** Gazebo collides the finger meshes; MuJoCo
   collides two 13.5 × 10 × 1.5 mm boxes per finger (PARAM-PAD-CONTACT-GEOM). A
   larger Gazebo sweep volume would explain a tray pushed 11.8 mm sideways and
   then flung.
2. **Contact stiffness/friction** are engine defaults on both sides, not matched.
3. **Mimic response** was checked and is not the cause: the upstream URDF has
   `0.5` and `−0.5` multipliers with opposite axes, which is symmetric.

Until item 1 is equalised the pair is not a fair comparison, and the disagreement
register below stays open. Gazebo still carries the collision/geometry and
batch-replay evidence from DTC-20261206-G1; those results are unchanged.

### Disagreement register (open)

| id | topic | Gazebo | MuJoCo | status |
|---|---|---|---|---|
| X-001 | gripper–tray contact events | none published | 16 pairs | open, Gazebo system defect |
| X-002 | grasp outcome on the 86 mm walls | tray displaced, no lift | lifted 117 mm | **open, unexplained** |
| X-003 | finger collision surface | mesh | 2 boxes per finger | open, suspected cause of X-002 |
| X-004 | contact stiffness / friction | gz defaults | mj defaults | open, not matched |

## 7. Failure taxonomy observed

| Class | Trigger seen | Evidence |
|---|---|---|
| `NO_CONTACT` / `GRASP_GEOMETRY_MISS` | not observed once the grasp axis matched the 86 mm walls | C2: 16 pairs in all sweeps |
| `INSUFFICIENT_GRIP_FORCE` | friction 0.20 with close 0.04 | C3 lift 0.05 mm |
| `SLIP_DURING_HOLD` | not observed vertically | C3 hold slip ≤ 0.53 mm |
| `TRANSPORT_ERROR` | horizontal carry | C4 7.12 mm |
| `INSERTION_MISALIGNED` | rim contact before seating | C5 2.45 mm high, 5.94 mm off |
| `RECOVERY_INEFFECTIVE` | arm-offset correction | C5 3.42 → 3.42 mm |
| `GRASP_LOST` | closure 0.04–0.05 | C5.4 tray dropped, 60–171 mm away |

## 8. Reproduction

```bash
# C2/C3, friction x closure sweep, 6 trials
MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c2c3.py \
  --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
  --out evidence/20261208_crm/mujoco_c2c3.json --frames <dir> --render

# C4/C5, nominal + recovery + closure sweep + tolerance probe
MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c4c5.py \
  --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
  --out evidence/20261208_crm/mujoco_c4c5.json --frames <dir>
```

Both scripts inject the tray (and the plate) into the checked-in model and set
friction on both sides of the contact pair. Raw outputs:
`evidence/20261208_crm/mujoco_c2c3.json`, `evidence/20261208_crm/mujoco_c4c5.json`
(full per-phase logs, including steps used and joint error per phase).

## 9. Claims

Allowed: gripper–tray contact with pairs/force/penetration; lift and 0.5 s hold;
transport and insertion outcomes with measured pose error and rim contact; the
0.25–0.5 mm lateral tolerance against the 0.5 mm/side clearance; closure-dependent
grasp loss; the failure taxonomy above.

Forbidden: grip-force calibration; PETG-HF friction measurement; real-robot grasp
or insertion capability; seating accuracy on the real fixture; Gazebo↔MuJoCo
agreement; cycle time or reliability; any chamfer/lead-in benefit.

## 10. Review corrections pending re-measurement

The scripts were corrected after review to (a) report the contact-frame normal
component instead of the resultant force, (b) stop the clearance probe at the
pocket floor and classify base versus rim contacts, (c) open the Gazebo gripper
before the descent and (d) render the same settled sequence that is measured.
The JSON snapshots above were produced by the earlier code. Re-run both scripts
on the 5090 host before citing the affected force, clearance, Gazebo and frame
numbers; until then they are historical measurements, not results of the
current scripts.
