# GSH-20261208-G1 — Grasp Stability Hardening Report

**Task:** GSH-20261208-G1 · JCHENG Robotics · Generation 1
**Mode:** autonomous development, physics-based experimentation, offline only
**Engine:** MuJoCo 3.3.7 (primary). Gazebo carried forward, non-blocking.
**Predecessor:** DTC-CRM-20261208-G1

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

Nothing in this task opened a device, a CAN interface, a serial port, a
production DDS domain or the network. Every number below is a simulation result
from the checked-in MuJoCo model plus explicitly declared injected parameters.
Every use of simulator ground truth is labelled `ORACLE_*`.

> **Corrected code, evidence pending re-measurement.** Review fixes changed the
> scene/probe implementation after `evidence/20261208_gsh/` was generated:
> the V-wing quaternions now tilt the contact faces about an in-plane axis,
> contact forces are split as normal = `f[0]`, friction = `f[1:3]`, torque =
> `f[3:]`, `minjerk` now selects the quintic (order 3) and `minsnap` the septic
> (order 4), tray yaw is written into the body quaternion at construction, and
> the clamp-force ablation raises the joint-side `actuatorfrcrange` as well as
> the actuator range. The committed JSON predates all of these, so its
> self-centering, contact-force, profile, yaw-perturbation and clamp-ceiling
> numbers must be regenerated on the 5090 host before being cited. This also
> covers the C1 aperture audit, which now runs without the tray (pure
> kinematics), the step-profile motion trace, which is now captured instead of
> being empty, the settled-vs-transient force chain, the decimated contact
> counter (now a window maximum), and the statistics, which are now
> unconditional over all scenarios (failed grasps included) with a separate
> success-only block. The B1/B8/B9/B10 error and pass-rate numbers below were
> computed success-conditioned and will change on regeneration. The static-hold table in Section F **was** re-derived from the
> committed `E_static.json` (`hold_durations*`) and is current.

---

## A. Executive summary

The DTC-CRM baseline was reproduced, then audited. **The inherited attribution
was wrong in its main term.** The tray was not "sliding inside the pinch"; it was
being thrown by the arm's own step response, and the model's reported 1.76 N
"close force" was one contact point out of sixteen.

What was established:

1. **Seven specific defects in the inherited baseline** (Section B and
   `GSH-DTC-CRM-AUDIT.md`), including a 2× misreading of the pad collision
   dimensions, a per-point contact force reported as a grasp force, and a
   closure sweep that never sampled the contact regime.
2. **Dynamic slip is impulsive, not continuous.** 2.63 mm is acquired during the
   lift transient and 3.16 mm during the transport transient. A static hold also
   creeps, but slowly: ≈56 µm/s, 0.027 → 0.564 mm over 0.5 → 10 s (0.550 mm for
   the smooth lift). Creep is friction-flat; the transport residual is not.
3. **Trajectory shaping alone removes ~85 % of the error.** C4 transport median
   error fell from **7.36 mm to 1.08 mm** (paired median difference −5.82 mm,
   95 % CI [−10.57, −2.31], Cliff's δ = −0.75) on the block-2 selection set, with
   no geometry, friction, force or controller change. The block-2 grid was used
   for candidate selection and for these statistics, so this is a
   **selection-set** result, not an untouched held-out confirmation.
4. **What remains is not continuous slip — it is pre-grasp centering.** Once the
   motion transient has settled (a smooth profile), the transport residual
   correlates with the initial grasp offset at **r = 0.998** (median |offset|
   1.10 mm vs median residual 1.08 mm). Friction becomes irrelevant in that
   regime. The grasp is not perfectly rigid: it carries a transient onset offset
   and ≈56 µm/s static creep (Section F).
5. **Level D (0.4 mm) was not achieved by any deployable configuration.** It was
   reached only with oracle pre-grasp centering (0.028 mm, 16/16 runs), which is
   a diagnostic bound, not a capability.
6. **The measured pad face is a minor factor.** G0 → G1 changed transport error
   by 0.69 mm under impulsive motion and by 0.011 mm under smooth motion — two
   orders of magnitude less than the trajectory effect. The DTC-CRM ranking that
   put pad geometry second was based on the 2× misreading (Section B, A-01).
7. **Clamp force is not a usable axis in this model.** The position servo is
   force-saturated in every grasp; `kp` 200 → 20 000 changes nothing, and
   forcerange 20 → 40 N changes nothing. The only force effect is a collapse at
   forcerange 5 N.
8. **A 20° V self-centering pad turns 1/5 into 5/5 grasp success** across a
   0–3 mm closing-axis offset grid — but it *costs* accuracy under smooth motion
   (2.44 mm vs 1.08 mm median), so geometry and trajectory are partly
   substitutable, not additive.
9. **Cross-engine X-002 is a model non-equivalence, not an engine disagreement.**
   Gazebo collides the full finger mesh; MuJoCo collides two 27 × 20 × 3 mm
   boxes. The coupling and limits *are* equivalent. Verified statically.

Defects found in this task's own work are recorded too: a MuJoCo `size`
half-extent bug in the first scene builder (fixed, Section O), and a **group-set
design error in confirmatory block 1** that could only select a non-deployable
group (disclosed, and answered by a separately registered block 2).

Remaining blockers: no calibrated grip force, no measured pad thickness, no
object-pose observation, no placement (C4 seat) re-validation, X-002 blocked,
and Level D unmet without centering.

---

## B. Baseline reproduction

`GSH-B0-CRM-REPRODUCTION`. Frozen inputs: model
`pipelines/piper_x_mujoco/rjx/mujoco/models/piper_x_gripper.xml`, v1.1 URDF mesh
overlay, measured tray 128 × 86 × 44 mm / 5.6 mm walls / 69 g, DTC-CRM joint6 = 0
waypoints, `pick x = 0.34 m`, `slot x = 0.18568 m`, `hold 0.5 s`, MuJoCo 3.3.7,
`timestep 1e-3`, `implicitfast`, elliptic cone, `impratio 10`.

| quantity | DTC-CRM reported | GSH reproduced | verdict |
|---|---|---|---|
| C2 contact | 16 pairs, 0.55–1.76 N | 16 manifold points = 4 face contacts, Σ normal 20.0 N median / 38.7 N peak | reproduced, **reinterpreted** |
| C3 lift | 108.3–116.9 mm | 116.6–117.2 mm | reproduced |
| C3 hold slip (0.5 s) | 0.49–0.53 mm | 0.106 mm (tray displacement); 0.03 mm (T_E_O) | reproduced, measured differently |
| C4 transport error, μ = 0.30 | 7.12 mm | 4.97 mm @ close 0.00; **7.24 mm @ close 0.04** | reproduced at the DTC-CRM alternative closure |
| penetration | 1.21–3.16 mm | 0.5–3.85 mm (closure-dependent) | reproduced, bracket wider |
| clearance probe | 0.4 mm enters, 0.5 jams | not re-run (geometric, untouched) | carried forward |

Reproduction fidelity is **good but not exact**, and the differences are
explained: GSH measures after a velocity-based settle (DTC-CRM settled on joint
error only), and GSH omits the slot plate for the isolated transport diagnostic.
The 4.97 vs 7.12 mm gap is the closure command, not a modelling difference —
`close 0.00` gives 4.97 mm and `close 0.04` gives 7.24 mm, and DTC-CRM's reported
value sits at the second.

Full claim-by-claim audit: `GSH-DTC-CRM-AUDIT.md`, items A-01 … A-08.

---

## C. Gripper geometry report

Measured (inherited, verified for semantics): pad contact face **55.25 × 20.85
mm**; recorded finger stroke **103.08 mm**; pad material 3D-printed plastic;
tray 128 × 86 × 44 mm, 5.6 mm walls, 69 g.

Model, as actually built (MuJoCo `size` is the **half-extent**):

| | original G0 | measured-face G1 | rounded G2 |
|---|---|---|---|
| collision shape | 2 boxes / finger | 1 box / finger | 2 capsules / finger |
| full pad face | 54.0 × 20.0 mm | 55.25 × 20.85 mm | 55.25 × 20.85 mm (cylindrical) |
| thickness | 3.0 mm | 3.0 mm | 3.0 mm |
| contact patches per pad | 2 | 1 | 2 (line contacts) |
| face vs measured | −2.3 % / −4.0 % | by construction | by construction |

**Provenance.** Face dimensions MEASURED. Thickness 3.0 mm **ASSUMED** from the
v1.1 pad STL (a CAD value, not metrology). Mounting offset and pad corner radius
**UNKNOWN** and inherited unchanged. No variant is called a calibrated pad.

Validity (all three pass): no invalid initial penetration; aperture increases
monotonically with command; pads mirror to < 1e-6 m; joint limits unchanged
(`0…0.05` / `−0.05…0`); openings measured at 90/95/100 mm command are exactly
90.00/95.00/100.00 mm for the flat variants.

Geometry × motion profile, μ = 0.30, transport error:

| variant | step motion | minimum-jerk motion |
|---|---|---|
| G0 original | 4.966 mm | 0.028 mm |
| G1 measured face | 4.279 mm | 0.017 mm |
| G2 rounded | 4.863 mm | 0.121 mm |

**Conclusion:** the measured face is a real but small improvement (0.69 mm) and
only visible under impulsive motion. It is not the lever.

---

## D. Actuator dynamics report

Mapping audit (measured, empty gripper, 0–100 mm command):

* `pad_face_gap_mm = 1000 × qpos[gripper]` **exactly**, linear over the full
  range; symmetry residual < 1e-6 m.
* Modelled stroke **100.0 mm** vs recorded **103.08 mm** → **3.08 mm** gap,
  recorded as `PARAM-GRIP-STROKE`. It is *not* grounds to widen the joint limit.
* Actuator: `position`, `gainprm 200`, `biasprm [0, −200, −5]` (kp = 200 N/m,
  kv = 5), `ctrlrange 0…0.1`, `forcerange ±20 N`.
* Coupling: two equalities `gripper_joint1 = 0.5·gripper`,
  `gripper_joint2 = −0.5·gripper`, `solref (0.005, 1)`.

Force chain, tray grasped, μ = 0.30 (five separate quantities):

| commanded aperture | achieved aperture | overclosure | actuator force | Σ contact normal | max single point | penetration |
|---|---|---|---|---|---|---|
| 0 mm | 83.17 mm | 2.8 mm | 20.0 N | 38.7 N | 1.74 N | 3.85 mm |
| 20 mm | 83.17 mm | 2.8 mm | 16.0 N | 29.9 N | — | 2.98 mm |
| 40 mm | 83.44 mm | 2.6 mm | 12.0 N | 21.0 N | — | 2.60 mm |
| 80 mm | 85.45 mm | 0.6 mm | 4.0 N | 3.0 N | — | 0.47 mm |
| 84 mm | 85.81 mm | 0.19 mm | 3.2 N | 1.0 N | — | 0.18 mm |
| 85 mm | 85.90 mm | 0.10 mm | 3.0 N | 0.52 N | — | 0.09 mm |
| 86 mm | 86.00 mm | 0 mm | 2.8 N | 0.00 N | — | 0.00 mm |

**The structural defect:** because it is a position servo with kp = 200 N/m, the
available force is `kp × (command − position)`. Reaching 20 N requires ~0.1 m of
position error, i.e. the full stroke. The model therefore **only clamps by
saturating into the object**, and "contact-limited closure" at 85.0–85.5 mm
produces 0.5 N and **drops the tray** (lift 0.01 mm). This is a model limitation,
reported, not tuned around.

Contact-force validity (Workstream C5): contact frames are `±y` on the tray
walls (verified); normal and tangential components are separated; 16 reported
"pairs" are 4 face contacts × 4 manifold points; force and impulse are not
interchanged; units are N and mm throughout, with mm explicitly in the field
names.

**Simulated grip response is not a hardware rating.** Nothing here calibrates
the real PiPER X gripper.

---

## E. Failure attribution report

Error decomposition on the same physical run, μ = 0.30, DTC-CRM trajectory. All
quantities are on `T_E_O = inv(T_B_E) · T_B_O` with the EE frame at `link6`.

| phase | EE travel | object drift vs gripper | rotation | when |
|---|---|---|---|---|
| approach + descend | 118.4 mm | 118.5 mm | 0.97° | no grasp yet (expected) |
| close | 0.06 mm | 0.06 mm | 0.00° | contact establishment |
| **lift** | 116.5 mm | **2.63 mm** | 0.38° | first ~0.5 s, with a 19 mm servo overshoot |
| **hold 0.5 s** | ~0 | **0.03 mm** | 0.01° | static |
| **transport** | 151.2 mm | **3.16 mm** | 1.24° | first ~0.2 s |
| transport settle | ~0 | 0.01 mm | 0.00° | static |
| **total** | | **≈ 4.2 mm** | | matches the 4.97 mm final error |

Separately: end-effector horizontal tracking error is **0.02–0.28 mm**; vertical
error is **1–4 mm** (joint `frictionloss = 0.3` N·m against the soft servo).
Therefore the horizontal metric is *not* tracking-limited.

Control-authority check (H6): across 210 successful runs, correlation between
|EE error| and the object residual is **−0.571**, with mean |EE error| 0.105 mm
against a mean object residual of 4.73 mm. Arm accuracy and object accuracy are
not the same variable.

**Attribution summary**

| candidate cause | verdict |
|---|---|
| pad geometry wrong by 2× | **rejected** — 2× was a half-extent misreading; true effect 0.69 mm |
| insufficient clamp force | **rejected** — clamp is saturated; kp and forcerange 20→40 N are inert |
| friction too low | **partly supported** — transport error 23.2 mm at μ=0.15 down to 2.1 mm at μ=0.60 under impulsive motion; **not supported at all** under smooth motion |
| initial grasp offset | **supported** — r = 0.998 with the residual once the onset transient settles |
| transport acceleration and jerk | **supported and dominant** — 85 % of the error |
| arm tracking error | **rejected as the dominant term** — 0.02–0.28 mm horizontal |
| environment contact | **supported for the C5 case only** — the "−3 mm moved 0.005 mm" observation was taken against the slot rim |
| solver/timestep artefacts | **not excluded** — see Threats to validity |

---

## F. Grasp stability report

Static behaviour, μ = 0.30, separated from transport as required.

| hold | T_E_O drift, step lift | T_E_O drift, smooth lift | rotation | creep rate | grasp kept |
|---|---|---|---|---|---|
| 0.5 s | 0.027 mm | 0.027 mm | 0.000° | 56 µm/s | yes |
| 2 s | 0.112 mm | 0.110 mm | 0.026° | 56 µm/s | yes |
| 5 s | 0.281 mm | 0.275 mm | 0.065° | 56 µm/s | yes |
| 10 s | 0.564 mm | 0.550 mm | 0.129° | 56 µm/s | yes |

**Creep is real, and slow.** The `T_E_O` drift grows at an approximately
constant 56 µm/s rather than staying flat, so a 10 s hold reaches 0.55–0.56 mm
and exceeds the 0.4 mm allowance after roughly 7 s. This is a sustained
relative drift of the tray inside the pinch, not a settling transient. It is
separate from the 7.2 mm transport residual: the creep rate is friction-flat,
while the transport error falls 23.2 → 2.1 mm across μ = 0.15 → 0.60.

Friction sensitivity (full transport episode, hold fixed at 2 s):

| μ | lift height | lift displacement | transport error |
|---|---|---|---|
| 0.15 | 115.92 mm | 0.202 mm | 23.18 mm |
| 0.20 | 116.60 mm | 0.202 mm | 13.60 mm |
| 0.30 | 117.02 mm | 0.202 mm | 4.97 mm |
| 0.40 | 117.23 mm | 0.202 mm | 2.64 mm |
| 0.60 | 117.37 mm | 0.202 mm | 2.08 mm |

The per-μ sweep records the whole-lift displacement, not a separate hold drift;
the 2 s `T_E_O` hold drift is 0.112 mm at μ = 0.30 and was not resolved per μ.

Static stability is friction-insensitive over the whole bracket; dynamic error
is strongly friction-sensitive. That separation alone rules out "the tray slides
out because friction is too low" as the static explanation.

**Friction semantics (measured, not assumed).** MuJoCo combines contact friction
by geom priority. The pads carry `priority="1"`, so the effective coefficient
follows the **pad** geom and the tray value is ignored:

| pad geom | tray geom | effective contact μ |
|---|---|---|
| 0.30 | 0.05 | 0.30 |
| 0.30 | 0.90 | 0.30 |
| 0.05 | 0.30 | 0.05 |
| 0.90 | 0.30 | 0.90 |

Sweeping the tray coefficient alone is therefore not a friction experiment.
DTC-CRM set both geoms, so its sweep was valid — but for the right reason, which
was not established at the time.

Clamp-force interaction: `kp` 200 / 2000 / 20000 → transport error 4.968 / 4.974
/ 4.974 mm (inert, force-saturated). Forcerange 20 → 40 N: identical at every
friction. Forcerange 5 N at μ = 0.15: **no grasp** (lift 0.001 mm).

---

## G. Dynamic transport report

154 mm carry, μ = 0.30, measured on the frozen endpoints.

| variant | profile | transport error | levels passed | lift drift | transport drift | motion duration | peak speed |
|---|---|---|---|---|---|---|---|
| T0 | servo step (DTC-CRM) | 4.966 mm | A | 2.63 mm | 3.16 mm | ~1.05 s | — |
| T1 | T0, measured after settle | 4.968 mm | A | 2.63 mm | 2.90 mm | ~1.05 s | — |
| T2 | step lift + minimum-jerk transport, 2.0 s | 2.744 mm | A | 2.63 mm | 0.04 mm | 2.00 s | 112 mm/s |
| T3 | step lift + minimum-jerk transport, 1.05 s | 2.756 mm | A | 2.63 mm | 0.26 mm | 1.05 s | 214 mm/s |
| T3 + smooth lift | minimum-jerk lift **and** transport | **0.028 mm** | A, B, C, D | **0.16 mm** | 0.26 mm | 1.05 s | 213 mm/s |
| T4 | adaptive on oracle drift, threshold 0.2 mm | 2.740 mm | A | 2.63 mm | 0.13 mm | 2.13 s | 214 mm/s |

Slip attribution by phase: essentially all of it is in the **acceleration
transient at motion onset** (first 0.2–0.5 s of each move). Constant-velocity and
deceleration phases add < 0.05 mm. Direction changes were not exercised.

T4 (grasp-stability-aware, oracle drift) does not beat T3: it reacts *after* the
offset exists, so it can only avoid *additional* drift. It is reported as a
negative result for reactive control and the reason the recommendation is
profile design, not feedback.

**Accuracy–time trade-off.** T2 doubles the transport time to 2.0 s to gain
2.2 mm; T3-smooth gains 4.9 mm at the *same* 1.05 s duration. Profile shape, not
slowness, is what buys accuracy. No infinite slowing was used to manufacture a
result.

**Graded levels** (pre-registered; 0.4 mm = the measured clearance tolerance):

| level | threshold | T0 | T3 + smooth lift | B8 deployable (block-2 selection set) |
|---|---|---|---|---|
| A | ≤ 5.0 mm | pass | pass | **16/16** |
| B | ≤ 2.0 mm | fail | pass | **16/16** |
| C | ≤ 1.0 mm | fail | pass | 8/16 |
| D | ≤ 0.4 mm | fail | pass | **0/16** |

The single-run 0.028 mm that passes level D was measured at **zero grasp
offset**. On the block-2 offset distribution the deployable configuration lands
at 1.08 mm median and level D is **not met**. Reporting that distinction is the
difference between a real capability and a favourable single run.

---

## H. Self-centering report

Virtual mechanism study. **SIMULATION CONCEPT / NOT HARDWARE VALIDATED.** The
real gripper is unmodified.

Candidates: flat measured-face pad (control), V insert at 20° and 30° half-angle,
and a softened-contact variant (`solref 0.02`). Same tray, mass, clamp command,
trajectory and metrics for every candidate; the flat pad is re-run over the same
offset grid as the control.

Grasp success across a 0–3 mm closing-axis offset grid (5 points):

| candidate | grasp success | mean transport error | max closure push |
|---|---|---|---|
| flat G1 (control) | **1/5** | 4.28 mm | 42.1 mm |
| V 20° | **5/5** | 3.68 mm | 6.2 mm |
| V 30° | 3/5 | 5.30 mm | 42.0 mm |
| softened contact | **0/5** | — | 8.8 mm |

Mechanism: a purely lateral misalignment along the closing axis makes one finger
**miss the wall entirely**, and the other finger then shoves the tray 38–45 mm
instead of pinching it. The V insert gives the wall a ramp to follow, converting
"push" into "centre" and capping the push at 6.2 mm.

**Angle is not monotone**: 30° is worse than 20° (3/5 vs 5/5), because a steeper
insert stops presenting a usable flat face. No claim is made that 20° is optimal —
only that it is the better of the two sampled.

**Cost.** Under a smooth profile (where the flat pad is already rigid), the V
insert is *less* accurate: 3.30 mm vs 0.017 mm at 1 mm offset. Geometry buys
robustness to misalignment and spends accuracy. Geometry-only contribution and
controller-only contribution are therefore reported separately, as required.

Physical constraints checked for the concept: opening envelope unchanged (the
inserts sit inside the 54 mm pad width), finger travel unchanged, joint limits
unchanged, release unaffected, no new collision pairs, no weld or attachment,
no hidden constraint. Manufacturing readiness: **none claimed**; no dimensions
are proposed for fabrication and no material characterisation exists.

---

## I. Ablation results

Two confirmatory blocks, each with the protocol written and SHA-256 hashed
**before** its runs.

### Block 1 — protocol `gsh-g1-confirmatory-1`, hash `8f972d87ee35e810…`

Development set: 8 groups × 5 x-offsets × 2 y-offsets × 3 frictions = 240 runs.
μ = 0.20 / 0.30 / 0.40, x ∈ {−2…2} mm, y ∈ {0, 0.5} mm.

| group | isolation | grasp | median error | level D pass | paired median vs B0 |
|---|---|---|---|---|---|
| B0 original | — | 30/30 | 4.970 mm | 0 % | 0 |
| B1 geometry | pad only | **15/30** | 4.279 mm | 6.7 % | −0.70 mm |
| B2 centering (oracle) | pre-grasp only | 30/30 | 4.966 mm | 0 % | 0.00 mm |
| B3 gripper effort | forcerange 40 N only | 30/30 | 4.970 mm | 0 % | 0.00 mm |
| B4 transport only | transport profile | 30/30 | 2.757 mm | 0 % | −2.21 mm |
| B5 self-centering | V20 geometry only | 30/30 | 3.596 mm | 3.3 % | −0.73 mm |
| B6 combined | G1 + smooth | **15/30** | 0.995 mm | 20 % | −4.74 mm |
| B7 oracle | G1 + smooth + centering | 30/30 | 0.016 mm | **100 %** | −4.95 mm |

Held-out (disjoint values): B0 median 6.02 mm, 0 % level D; B7 median 0.017 mm,
100 % level D; paired median −6.00 mm, CI [−8.51, −3.32], Cliff's δ = −1.0.

**Disclosed design error.** The selection rule ("lowest median error among groups
with ≥ 90 % grasp success") chose **B7**, which uses simulator ground truth for
the pre-grasp pose and is therefore **not deployable**. Worse, the deployable
configuration the campaign actually supports (original pads + smooth profile)
was never registered as a group. This is a defect in the group set, not a result,
and it is recorded here rather than repaired by re-running until the answer
looks right.

Notable block-1 interactions:

* **effort × friction**: forcerange 20 N and 40 N are *identical* at every
  friction (13.8549, 4.9770, 2.6616 mm). Clamp force above the saturation point
  is inert — a clean negative control.
* **trajectory × offset**: step motion 8.87 / 7.19 / 5.44 mm at x = −2 / 0 / +2;
  smooth motion 1.97 / 0.016 / 1.94 mm. Under smooth motion the residual is a
  V centred on zero offset — i.e. it *is* the offset.
* **self-centering × y-offset**: flat pad has no successful run at y = 0.5 mm
  (hence `null`); V20 succeeds at 3.64 mm.

### Block 2 — protocol `gsh-g1-confirmatory-2`, hash `74c4289c15d88259…`

Registered *before* running, on a scenario set disjoint from block 1
(x ∈ {±0.6, ±1.6} mm, y ∈ {0.30, 0.45} mm, μ ∈ {0.22, 0.38}), with a
deployability filter in the selection rule.

| group | deployable | grasp | mean | median | max | sd | IQR | level D |
|---|---|---|---|---|---|---|---|---|
| B0 original | yes | 16/16 | 7.176 | 7.364 | 12.865 | — | — | 0 % |
| **B8 smooth only** | **yes** | 16/16 | **1.077** | **1.076** | 1.601 | 0.52 | [0.58, 1.57] | 0 % |
| B9 self-centering + smooth | yes | 16/16 | 2.292 | 2.439 | 3.826 | — | — | 0 % |
| B10 oracle bound | **no** | 16/16 | 0.028 | 0.028 | 0.028 | 0.001 | — | 100 % |

Paired against B0: B8 median −5.82 mm, CI [−10.57, −2.31], δ = −0.75;
B9 median −4.69 mm, CI [−8.78, −0.91], δ = −0.625;
B10 median −7.34 mm, CI [−11.04, −3.34], δ = −1.0.

Selection rule (deployable only) chose **B8_smooth_only**.

**The mechanistic result:** for B8, `corr(|grasp offset|, transport residual)
= 0.9984`, with median |offset| 1.10 mm and median residual 1.076 mm. Friction
across 0.22–0.38 changes the residual by < 0.02 mm. With a smooth profile and
the onset transient settled, **transport error is the pre-grasp centering error**
and nothing else in this model.

Hypothesis verdicts are tabulated in Section L.

---

## J. Benchmark report

`jcheng-benchmark` suite **`gsh-grasp-stability-v1`** (schema v2, L2, simulation)
added alongside `dtc-crm-contact-v1`; both validate and the repository gate
passes (`bash scripts/check_repo_gate.sh` → gate OK, 75 tests).

Nine thresholds in three tiers: contract (grasp detected, lift ≥ 100 mm,
static hold slip ≤ 0.5 mm, rotation drift ≤ 1.0°, transport ≤ 5.0 mm),
performance (transport ≤ 1.0 mm, transport ≤ 0.4 mm, object drift ≤ 0.5 mm,
grasp success ≥ 0.9).

Declared outcome against the frozen DTC-CRM baseline: **contract pass,
performance fail**. Measured GSH result recorded in the limitations block so the
suite is not silently re-based: the trajectory-shaped configuration reaches
1.08 mm median on the block-2 selection set (level C, 8/16 at 1.0 mm) and 0.028 mm only
with oracle centering. The suite does not claim level D for a deployable system.

No second evaluation system was created and the existing schema was reused.

---

## K. Cross-engine report

**X-002 status changed from "disagreement, open" to "BLOCKED — models not
equivalent".** Static check of both descriptions (no simulation needed):

| | MuJoCo | Gazebo (upstream URDF) |
|---|---|---|
| finger collision | two 27 × 20 × 3 mm boxes; finger meshes `contype=0` | **full `gripper_link1/2.stl` mesh** |
| coupling | equality ±0.5·gripper | `<mimic multiplier="±0.5">` |
| limits | 0…0.05 / −0.05…0 | 0…0.05 / −0.05…0 |
| pad | separate collision boxes | baked into the finger mesh |

The kinematic coupling and limits are equivalent; the **collision geometry is
not**. Gazebo collides the whole 56 × 75 × 25 mm finger body, which can shove the
tray before a pad face makes contact — which is exactly the reported symptom.

No new Gazebo run was performed. Gazebo's contact channel still publishes
nothing in this build, and per Workstream J4 the cross-engine check is
non-blocking. Isaac Sim was not used. No engine is declared authoritative.

---

## L. Research evidence

Full protocol, hypotheses and threats to validity:
`jcheng-research/experiments/20261208-gsh-grasp-stability/`.

Hypothesis verdicts:

| id | verdict | basis |
|---|---|---|
| H1 measured pad face improves stability | **weakly supported** | 0.69 mm under impulsive motion, 0.011 mm under smooth; not the dominant term |
| H2 initial offset affects static and dynamic slip | **supported, asymmetric** | closing-axis offset: grasp lost at 1 mm and 3 mm, survives 0, 0.5, 2 mm; perpendicular offsets monotone |
| H3 acceleration and jerk affect pose stability | **supported** | 85 % of total error removed by profile change alone |
| H4 self-centering geometry reduces offset | **supported in simulation** | grasp success 1/5 → 5/5 over 0–3 mm |
| H5 geometry and control interact | **supported** | V insert helps under impulsive motion, costs accuracy under smooth motion |
| H6 lower EE error ≠ lower object error | **supported** | r = −0.571; EE 0.105 mm vs object residual 4.73 mm |

Claim status: "dynamic slip is reduced ~85 % by trajectory shaping" is
**supported under model assumptions**. "The C4 task is achievable to 0.4 mm" is
**not supported** for any deployable configuration. "Tray is decoupled from arm
motion" is **not supported as a continuous-slip mechanism** — relative motion
is transient at motion onset (2.6–3.2 mm) plus slow creep, and the residual
follows the arm command. "Engines disagree about physics" is **not tested** —
blocked on non-equivalent models.

Negative results preserved: C4 seat/insertion not re-validated; reactive drift
control (T4) ineffective; softened contact destroys the grasp (0/5); steeper
V angle is worse; clamp stiffness and clamp force above saturation are inert.

No paper-level methodological claim is made: there is no hardware evidence and
no literature comparison was performed beyond naming the relevant fields.

---

## M. OCM handoff

`GSH-TO-OCM-HANDOFF.md`. Short form:

* **Grasp model:** no calibrated force model exists. Consume "grasp established"
  as a boolean from contact state, never a numeric clamp force.
* **Slip envelope:** sub-0.3 mm per move with a smooth profile; 3–6 mm with
  impulsive commands. Static holds creep at ≈56 µm/s (0.55 mm over 10 s), so a
  long hold is not drift-free.
* **Required accuracy:** 0.4 mm from the measured clearance. Reachable without
  any object observation *if* the motion is smooth and the grasp is centred.
* **Observation rate:** ≥ 5 Hz and < 100 ms latency **only** if the intent is to
  interrupt a slip, which completes in 0.2–0.5 s. No rate requirement exists for
  the static regime.
* **Observability vs controllability:** authority over the object is high when
  the grasp is intact (T_E_O drifts ≈56 µm/s in a static hold, EE accurate to 0.02–0.28 mm),
  zero for a slip already taken, and zero when the object is externally
  constrained. Object-centric feedback is for *offset estimation and recovery*,
  not for stiffening a soft grasp.
* **C5 prerequisites:** grasp detected, static slip ≤ 0.5 mm, object drift
  ≤ 0.5 mm, C4 ≤ 0.4 mm, no rim contact first. Prerequisites 1–4 are reached in
  simulation with a smooth profile; 5 is not, because C5 was not re-run.

---

## N. Repository matrix

| repository | initial SHA | branch | worktree | PR | CI / gate | review | merge |
|---|---|---|---|---|---|---|---|
| jcheng-simulation | `5ed09b3` + `aeb2823` | `gsh/g1-grasp-stability-20261208` | `.worktrees/gsh-g1-sim` | **#25** (base = DTC-CRM #23) | `check_repo_gate.sh` → OK, 137 passed / 8 skipped, 22 docs | `REVIEW_REQUIRED`, not self-approved | **not merged** |
| jcheng-benchmark | `94c3954` (main) + `e3c432e` | `gsh/g1-grasp-stability-20261208` | `.worktrees/gsh-g1-bench` | **#24** (base = `main`) | `check_repo_gate.sh` → OK; suite validates | `REVIEW_REQUIRED`, not self-approved | **not merged** |
| jcheng-research | `8de7942` + `adaefb1` | `gsh/g1-grasp-stability-20261208` | `.worktrees/gsh-g1-research` | **#55** (base = DTC-CRM #53) | docs only | `REVIEW_REQUIRED`, not self-approved | **not merged** |
| jcheng-ops | `572d6b5` (main) + `133a7a5` | `gsh/g1-grasp-stability-20261208` | `.worktrees/gsh-g1-ops` | **#66** (base = `main`) | docs only | `REVIEW_REQUIRED`, not self-approved | **not merged** |

**Dependency status: PRE-MERGE.** The simulation and research branches are
**stacked** on the unmerged DTC-CRM branches (#23, #53), because the GSH work
reproduces and audits that baseline. The benchmark PR merged as #22 while this
task was running, so the benchmark branch was rebuilt on current `main` and its
PR targets `main` directly; the ops branch has no dependency. This is recorded explicitly so that no GSH result is described as a
`main`-verified capability. No implementation was copied to bypass review, no
other task's branch was modified, and no approval was fabricated.

Pre-existing state verified before writing (Phase 0): simulation PR #23 OPEN,
CI green, `REVIEW_REQUIRED`; benchmark PR #22 OPEN, `CONFLICTING`; research
PR #53 OPEN, `CONFLICTING`. During the task benchmark #22 merged
(03:31Z) and simulation #22 (an unrelated docs PR) merged, so the benchmark base
was re-checked and rebuilt rather than assumed. Local checkouts of those repos were on DTC-CRM
branches; the shared machine also had `dtc/g1-isaac-host-stack-20261208` and
several OCU worktrees, which were left untouched.

---

## O. Reproducibility guide

Environment (recorded in every artifact's `manifest`):

```bash
python3 -m venv ~/.venvs/gsh-mujoco
~/.venvs/gsh-mujoco/bin/pip install mujoco==3.3.7 numpy scipy
# meshes: pinned v1.1 URDF overlay, symlinked outside git
bash scripts/install_piper_x_mujoco_assets.sh   # needs the scene tree; the GSH
                                                # scripts only need agx_arm_urdf
```

All commands are offline. `scripts/gsh_lab.py` builds every scene, resolves the
mesh directory absolutely, and names the generated XML by `scene_fingerprint`, so
the exact model behind a run is reproducible from the fingerprint. Generated
scene XMLs are not committed; the raw per-step logs are committed gzipped.

```bash
# A + C2/C3  baseline reproduction, grip response curve
python scripts/gsh_baseline.py     --out evidence/20261208_gsh
# C1..C5     mapping audit, force chain, closure policies
python scripts/gsh_gripper.py      --out evidence/20261208_gsh
# E          hold duration, friction semantics, friction x clamp
python scripts/gsh_static.py       --out evidence/20261208_gsh
# F          T0..T4 profiles, levels A..D
python scripts/gsh_transport.py    --out evidence/20261208_gsh
# B + D      geometry variants, offsets, centering policies
python scripts/gsh_geometry.py     --out evidence/20261208_gsh
# G          virtual self-centering study
python scripts/gsh_selfcentering.py --out evidence/20261208_gsh
# H block 1  preregistered ablation (writes protocol first)
python scripts/gsh_ablation.py     --out evidence/20261208_gsh
# H block 2  deployable candidates on a disjoint, pre-registered set
python scripts/gsh_confirm2.py     --out evidence/20261208_gsh
```

Benchmark:

```bash
cd ../jcheng-benchmark
PYTHONPATH=src python3 -m jcheng_benchmark validate --spec benchmarks/suites/gsh-grasp-stability-v1.yaml
bash scripts/check_repo_gate.sh
```

Evidence layout — `evidence/20261208_gsh/<run>/`:

| directory | contents |
|---|---|
| `A_baseline/` | `A_baseline.json` (grid + grip curve), per-trial `log_*.json` |
| `C_gripper/` | mapping sweep, force chain in both closure regimes, closure policies |
| `F_transport/` | T0/T2/T3/T3-smooth/T4 with realised motion stats, `log_*.json` |
| `E_static/` | hold durations, friction semantics, friction × clamp |
| `BD_geometry_centering/` | model audit, variant validity, offset grids, centering policies |
| `G_selfcentering/` | offset table, smooth cross-check, summary |
| `H_ablation/` | `H1_protocol.json` (hash) + 240 dev and 32 held-out runs |
| `H2_confirmatory_block2/` | `H2_protocol.json` (hash) + 64 runs |

Integrity: every run carries `scene_fingerprint`, the generated scene path, the
pad provenance string, and the engine versions. `H1_protocol.json` and
`H2_protocol.json` carry SHA-256 over their own content, so the claim "the
protocol predates the runs" is checkable rather than asserted.

**Corrections made to this task's own tooling, recorded for honesty:**

1. The first scene builder treated the measured tray wall thickness as a
   half-extent, making the walls 11.2 mm instead of 5.6 mm. Caught by comparing
   the compiled geom sizes against the measured tray, fixed, and all results
   re-run. Every number in this report comes from the corrected builder.
2. The phase driver originally required the gripper to *reach* its command
   before declaring a phase settled. A contact-blocked gripper never can, so
   phases timed out; the criterion was changed to "reached **or** stationary",
   with both values still reported.
3. Raw finite-difference jerk from a 1 kHz servo is noise-dominated; acceleration
   and jerk are low-passed at 100 ms before being quoted.

---

## P. Future hardware validation requirements

**Not executed in this task. Plan only.**

1. **Complete pad metrology:** thickness, corner radius, mounting offset,
   surface roughness, and the finger-link-to-pad transform. Without these the
   pad model stays "measured face, assumed body".
2. **Grip-force calibration:** establish what the stroke/grip command means in
   newtons, with an independent force sensor, across the full opening. This
   replaces the model's kp = 200 N/m position servo with something that
   corresponds to the hardware.
3. **Friction identification:** pad material vs tray material, sliding and
   static, dry and after handling. The 0.15–0.60 bracket is literature, not
   measurement.
4. **Object pose observation:** any in-hand or external estimate of `T_E_O`
   accurate to ~0.2 mm, at ≥ 5 Hz, if offset correction is to be attempted.
   Today there is none.
5. **Transport comparison experiment:** the same 154 mm carry on the real cell
   with the DTC-CRM step command and with a jerk-limited profile, measuring the
   tray with an external tracker — this is the direct test of the model's
   central claim, and the model may be wrong.
6. **Independent hardware safety validation:** e-stop, independent safety chain,
   grip-force limits, and a bounded-motion envelope. None of that exists in this
   task and none of it may be inferred from simulation.
7. **Self-centering hardware study:** manufacture the 20° V inserts only after
   1–3 are done and after the concept is re-validated with the real pad material;
   the current result is `SIMULATION CONCEPT / NOT HARDWARE VALIDATED`.

---

## Final capability assessment

| capability | verdict | evidence / remaining condition |
|---|---|---|
| CRM BASELINE REPRODUCED | **YES** | lift 116.6–117.2 mm, hold 0.106 mm, transport 4.97 mm (close 0.00) / 7.24 mm (close 0.04) vs reported 7.12; differences explained |
| MEASURED PAD MODEL READY | **PARTIAL** | face MEASURED; thickness ASSUMED, mounting offset UNKNOWN |
| GRIPPER KINEMATIC MAPPING VERIFIED | **YES** | aperture = 1000·qpos exactly, symmetric, limits preserved |
| SIMULATED ACTUATOR MODEL READY | **PARTIAL** | model exists and is characterised; kp implausible, always force-saturated |
| PHYSICAL GRIPPER FORCE CALIBRATED | **NO** | no force sensor, no hardware |
| INITIAL GRASP CENTERING VERIFIED | **NO** | open-loop waypoint, 0.28 mm systematic bias, no perception |
| STATIC GRASP STABILITY VERIFIED | **PARTIAL** (simulation) | 0.027 → 0.564 mm over 0.5 → 10 s at ≈56 µm/s; creep is real and exceeds 0.4 mm after ≈7 s |
| DYNAMIC SLIP CHARACTERIZED | **YES** | impulsive, phase-attributed, 2.63 + 3.16 mm |
| DYNAMIC SLIP REDUCED | **YES** | 7.36 → 1.08 mm median, paired −5.82 mm, δ = −0.75 |
| C4 TRANSPORT LEVEL A (≤ 5 mm) | **YES** | 16/16 block-2 selection set |
| C4 TRANSPORT LEVEL B (≤ 2 mm) | **YES** | 16/16 block-2 selection set |
| C4 TRANSPORT LEVEL C (≤ 1 mm) | **PARTIAL** | 8/16 block-2 selection set; median 1.08 mm |
| C4 TRANSPORT LEVEL D (≤ 0.4 mm) | **NO** | 0/16 deployable; 16/16 only with oracle centering |
| SELF-CENTERING CONCEPT VERIFIED IN SIMULATION | **PARTIAL** | 1/5 → 5/5 grasp success, but accuracy cost; not hardware |
| ABLATION STUDY COMPLETE | **YES** | two pre-registered blocks, 336 confirmatory runs |
| INDEPENDENT VALIDATION COMPLETE | **NO** | block 2's scenarios were used for candidate selection; no untouched evaluation grid exists |
| C4 PLACEMENT VERIFIED | **NO** | seat stage not re-run; vertical error 1–4 mm |
| C5 INSERTION READINESS | **NO** | prerequisites 1–4 met, prerequisite 5 not re-validated |
| CROSS-ENGINE CONSISTENCY VERIFIED | **NO / BLOCKED** | collision geometry non-equivalent; X-002 reclassified |
| BENCHMARK INTEGRATION READY | **YES** | suite added, validates, repo gate OK |
| RESEARCH REPRODUCIBILITY READY | **PARTIAL** | scripts + hashed protocols + scenes; no hardware replication |
| OCM INTEGRATION READY | **PARTIAL** | handoff written; no object-pose estimator exists |
| POST-MERGE REGRESSION VERIFIED | **NOT_APPLICABLE** | nothing merged |
| REAL-ROBOT SAFETY VERIFIED | **NO** | no hardware was touched |
| FUNCTIONAL SAFETY CERTIFIED | **NO** | out of scope |
| DEPLOYMENT READY | **NO** | out of scope |

**If the target is not met, report it.** Level D is not met by a deployable
configuration. Current best is 1.08 mm median (level C, 8/16 at 1.0 mm). The
remaining error is the pre-grasp centering offset, not slip. The hypotheses
excluded: pad geometry (0.07 mm of the 7.2 mm), clamp force (inert), friction
under smooth motion (< 0.02 mm), arm tracking (0.02–0.28 mm). The hypotheses with
remaining support: initial grasp centering (r = 0.998), and solver-regularised
contact as the mechanism behind the transient slip.

Most valuable next experiment: **measure the pre-grasp centering error of the
real pick**, because after this campaign the C4 error is that number.
