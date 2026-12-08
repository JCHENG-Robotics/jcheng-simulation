# DTC-CRM-20261208-G1 — Contact-Rich Manipulation Report

**Task:** DTC-CRM-20261208-G1 · advance the PiPER X twin from collision/static
contact to instrumented C2 (gripper–object contact), C3 (grasp/lift/hold/release),
C4 (transport/placement), C5 (alignment/insertion), with cross-engine validation,
uncertainty analysis, failure classification, bounded recovery, historical data
comparison and Benchmark/Research integration.

**Status:** C2 PASS · C3 PASS (declared limits) · C4 **FAIL** · C5 **FAIL** ·
cross-engine **DISAGREEMENT (open)** · historical **BLOCKED**.

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

Nothing in this task opened a device, a CAN interface, a serial port or a DDS
domain other than the offline simulation domains (43 / `jcheng-sim`). All numbers
are simulation results and are labelled as such. Isaac Sim remained optional and
non-blocking and was not used.

## 1. Headline

The measured tray (128 × 86 × 44 mm, 5.6 mm walls, 69 g) can be **contacted and
lifted** by the modelled gripper, but it **cannot be placed into the measured
129 × 87 mm slot** with the current open-loop plan:

| Stage | Result | Key number |
|---|---|---|
| C2 contact | PASS | 16 contact pairs in every trial, with force and penetration |
| C3 lift/hold/release | PASS (5/6) | 116 mm lift, 0.49–0.53 mm hold slip |
| C4 transport | **FAIL** | **7.12 mm** arrival error over 154 mm |
| C5 insertion | **FAIL** | **2.45 mm** high, 5.94 mm off, rim contact |
| clearance tolerance | measured | **0.4 mm enters, 0.5 mm jams** |
| sensitivity (27 combos) | none pass | best 4.98 mm, median 10.95 mm |

The gap is not grasp geometry and not friction tuning: the tray **slides inside
the pinch**, so it is decoupled from arm motion. A −3 mm arm correction moved the
tray 0.005 mm.

## 2. Workstreams

### C2 — instrumented contact: PASS

Gazebo cannot supply this: the 8.15.0 build loads `gz::sim::systems::Contact` but
publishes nothing on `/world/<world>/contacts` ("No publishers"), verified also in
a minimal dartsim world. Contact evidence therefore comes from MuJoCo
(`MjData.contact`, `mj_contactForce`).

- 6 trials: friction 0.20/0.30/0.40 × closure 0.00/0.04.
- 16 pairs every time; peak close force 0.55–1.76 N; penetration 1.21–3.16 mm.
- Penetration that large is a rigid-box artifact of commanding closure past the
  measured 86 mm gap, not a calibrated squeeze.

### C3 — grasp / lift / hold / release: PASS, 5 of 6

- Lift 108.3–116.9 mm; hold slip 0.49–0.53 mm over 0.5 s.
- One failure: friction 0.20 with 0.04 closure → `INSUFFICIENT_GRIP_FORCE`
  (lift 0.05 mm).
- Release returns the tray to rest in every case.

### C4 — transport: FAIL

- Pick at x = 0.34 m, carry 154 mm to the slot centre x = 0.18568 m.
- Arrival error **7.12 mm**, hold drift 1.20 mm/0.5 s, negligible tilt.
- Failure class `TRANSPORT_ERROR`.

### C5 — staged insertion: FAIL

Stages executed: pre-grasp → descend → close → lift → transport → hold →
PRE_INSERTION probe → bounded correction → insertion → verification → release →
retreat. All stages ran; the insertion stage failed physically.

- PRE_INSERTION error 3.42 mm; bounded −3 mm correction → 3.42 mm (no change).
- Rim contact before seating; final bottom 6.67 mm vs 4.23 mm pocket floor
  (**2.45 mm high**), lateral 5.94 mm, tilt 2.28°.
- Failure class `TRANSPORT_ERROR` → `INSERTION_MISALIGNED`; the recovery is
  reported as `RECOVERY_INEFFECTIVE`.

**Clearance ablation** (quasi-static geometric probe, no gripper): 0.0–0.4 mm
offsets enter, 0.5 mm jams, in both axes, independent of friction. The measured
0.5 mm/side clearance therefore buys 0.4 mm of alignment, and the plan delivers
7.12 mm.

**Closure sweep**: only full closure carries the tray (7.12 mm off); 0.045/0.05
lose it entirely (60–171 mm away). No closure meets 0.4 mm.

### Cross-engine: disagreement, open

Same joint6 = 0 branch, same pick point, same tray, six action steps succeeding in
each engine:

| | Gazebo 8.15 (bullet-featherstone) | MuJoCo 3.17 |
|---|---|---|
| contact events | none published | 16 pairs |
| tray after close | pushed to y = +11.8 mm | held centred |
| tray after lift | flung to (0.576, −0.184) | lifted 116.7 mm |

Mimic joints were checked and are symmetric (0.5 / −0.5, opposite axes), so they
are not the cause. Open candidates: Gazebo collides the finger meshes where
MuJoCo collides two boxes per finger, and contact stiffness/friction are unmatched
defaults. Registered as X-001…X-004. **No engine is declared correct.**

### Parameter uncertainty: 27 scenarios

Grid: friction {0.20, 0.30, 0.40} × closure {0.00, 0.02, 0.04} × mass
{0.069, 0.120, 0.200 kg}. Grasp retained in 7; best 4.98 mm; median 10.95 mm;
**0 combinations** meet 0.4 mm. The clearance threshold is friction-independent.
The negative result is therefore a property of the modelled grasp, not one
unlucky parameter guess.

### Historical data (1127-20, 20 episodes)

- Per-episode grasp/release detection already exists and is unchanged.
- Joint-convention check: the arm columns are **degrees** and the gripper is **mm**;
  reading them as radians puts the tool 0.28 m below its own base. A
  32-combination sign search peaks at j2/j4/j5 negated (92 % plausible) but still
  leaves a −0.106 m floor.
- A sim-to-real trajectory comparison is therefore **BLOCKED** for a second,
  independent reason (the first being that no recording places the product in the
  tray).

### Benchmark / Research

- `jcheng-benchmark`: new suite **`dtc-crm-contact-v1`** (schema v2, L2) with
  thresholds taken from measured geometry — transport ≤0.4 mm, seat error ≤0.8 mm,
  insertion ≥0.9. The declared baseline does not pass, and the limitations say so.
- `jcheng-research`: experiment **`20261208-dtc-crm-contact-envelope`** with
  `design.md` and `result.md`. The design is explicitly labelled **retrospective**
  (thresholds post-date the runs), so no pre-registration claim is made.

### Process governance

- Three leaked `parameter_bridge` processes were found from earlier runs (21 min,
  15 min old) and killed by PID after verifying they were mine.
- Root cause: terminating the `ros2 run` wrapper leaves the bridge child alive.
  `scripts/dtc_crm_c2c3.py` now starts the bridge in its own session and kills the
  process group.
- Leftover simulation processes after this task: **0**.

## 3. What is needed to close C4/C5

Ranked by effect:

1. **Grip force / finger-stroke calibration** (PARAM-GRIP-STROKE). Closure is
   currently a command; the survey shows the grasp is extremely sensitive to it.
2. **Replace the box contact primitives with the measured pad face**
   (PARAM-PAD-CONTACT-GEOM). Two 13.5 × 10 × 1.5 mm boxes per finger are probably
   exaggerating slip.
3. **In-hand pose feedback or a self-aligning/rigid grasp.** Arm-level correction
   provably does not move the tray.
4. **Tray corner radius / chamfer** and confirmed **plate envelope / pickup pose**
   — the assumed 160 × 125 plate forces the pickup ≥134 mm from the slot centre.
5. **Joint conventions** for the real recordings, to unblock the historical
   comparison.

## 4. Claim ledger

Allowed:

- gripper–tray contact occurs, with recorded pairs, normal force and penetration;
- the tray is lifted and held 0.5 s in the MuJoCo model at the stated parameters;
- the transport and insertion outcomes, with measured pose error and rim contact;
- the alignment the measured clearance allows (0.4 mm), and that the current plan
  does not achieve it, across 27 parameter combinations;
- the failure taxonomy and the bounded-recovery ineffectiveness;
- that Gazebo and MuJoCo disagree on the grasp.

Forbidden (not claimed anywhere in this task):

- grip-force calibration, PETG-HF friction measurement, pad-material behaviour;
- real-robot grasp, transport, insertion or seating capability;
- Gazebo↔MuJoCo agreement;
- cycle time, reliability, or production readiness;
- any chamfer/lead-in benefit;
- that Isaac Sim was validated.

## 5. Reproduction

All scripts are in `jcheng-simulation` (`scripts/`); raw JSON and figures in
`evidence/20261208_crm/`, detail in `docs/DTC-CRM-C2-C5-CONTACT-EVIDENCE.md`.

```bash
# C2/C3 (friction x closure, 6 trials)
MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c2c3.py \
  --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
  --out evidence/20261208_crm/mujoco_c2c3.json --frames <dir> --render

# C4/C5 (nominal + recovery + closure sweep + clearance probe)
MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_mujoco_c4c5.py \
  --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
  --out evidence/20261208_crm/mujoco_c4c5.json --frames <dir>

# Tier-2 sensitivity (27 carry scenarios + 15 clearance probes)
MUJOCO_GL=glfw DISPLAY=:0 python3 scripts/dtc_crm_sensitivity.py \
  --model ~/rjx/piper_x/mujoco/models/piper_x_gripper.xml \
  --out evidence/20261208_crm/sensitivity.json

# Gazebo paired scenario (contact channel unavailable, motion only)
source /opt/ros/jazzy/setup.bash; source install/setup.bash
JCHENG_ASSET_ROOT=~/.local/share/jcheng/assets python3 scripts/dtc_crm_c2c3.py \
  --out evidence/20261208_crm/gazebo_c2c3_joint6zero.json
```

## 6. Open items carried forward

| id | item | owner | effect |
|---|---|---|---|
| CRM-SD-001 | pad contact geometry is a model approximation | simulation | exaggerates slip |
| CRM-SD-002 | grip force uncalibrated (stroke semantics) | field | closure is not a force |
| CRM-SD-003 | friction is literature-only | field | sensitivity bracket only |
| CRM-SD-004 | Gazebo contact system publishes nothing | simulation | no Gazebo contact evidence |
| CRM-SD-005 | X-002 engine disagreement unresolved | simulation | no authoritative engine |
| CRM-SD-006 | recordings' joint conventions unknown | field | historical comparison blocked |
| CRM-SD-007 | plate envelope / pickup pose assumed | field | layout constraint |

These are proposed for the ops technical-debt registry; they are not yet imported
there, because that registry is fed by audit imports and has a lock file, and
adding entries by hand was not authorised.

## 7. Files

- `docs/DTC-CRM-C2-C5-CONTACT-EVIDENCE.md` — full method, tables, figures,
  disagreement register.
- `docs/DATASET-EPISODE-IDENTIFICATION.md` — 1127-20 joint-convention check.
- `DTC-CRM-PARAMETER-CLARIFICATION.md` — what is still needed from the field.
- `ros2_ws/.../physical_parameters.yaml` — registry, incl. PARAM-PAD-CONTACT-GEOM
  and PARAM-GRASP-RIGIDITY.
- `evidence/20261208_crm/` — `mujoco_c2c3.json`, `mujoco_c4c5.json`,
  `sensitivity.json`, `gazebo_c2c3_joint6zero.json`,
  `gazebo_c2c3_no_contact.json`, `processes.json`, `figures/` (18 renders).
- `scripts/dtc_crm_mujoco_c2c3.py`, `scripts/dtc_crm_mujoco_c4c5.py`,
  `scripts/dtc_crm_sensitivity.py`, `scripts/dtc_crm_c2c3.py` (Gazebo).
- `jcheng-benchmark/benchmarks/suites/dtc-crm-contact-v1.yaml`.
- `jcheng-research/experiments/20261208-dtc-crm-contact-envelope/`.
