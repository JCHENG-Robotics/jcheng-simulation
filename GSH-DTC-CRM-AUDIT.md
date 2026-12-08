# GSH-G1 — Audit of the DTC-CRM Baseline Claims

**Task:** GSH-20261208-G1 · Workstream A1 (freeze and verify) and C2/C5
(actuator and contact-force semantics).
**Purpose:** before reproducing anything, check whether the inherited numbers
mean what the DTC-CRM report says they mean. Each item below is a claim in
`DTC-CRM-20261208-G1-REPORT.md` that does not survive re-measurement.

```
OFFLINE ONLY / NO REAL ROBOT MOTION
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

All re-measurements are from the checked-in model
`pipelines/piper_x_mujoco/rjx/mujoco/models/piper_x_gripper.xml` with the
measured tray injected as a free body (128 × 86 × 44 mm, 5.6 mm walls, 69 g).
Engine: MuJoCo 3.3.7, timestep 1 ms, `implicitfast`, elliptic cone, `impratio=10`.
Commands and scene files are in `scripts/gsh_lab.py` and the run artifacts under
`evidence/20261208_gsh/`.

---

## A-01 — The pad collision boxes are 2× larger than reported

**Claim:** "Two 13.5 × 10 × 1.5 mm boxes per finger are probably exaggerating slip."

**Finding:** MuJoCo box `size` is the **half-extent**. The model declares
`size="0.0135 0.0100 0.0015"`, so each box is **27 × 20 × 3 mm**, not
13.5 × 10 × 1.5 mm. Two of them make a contiguous **54 × 20 × 3 mm** pad face,
which is within 2.3 % of the measured 55.25 mm width and 4 % of the measured
20.85 mm height.

**Consequence:** the modelled pad was already close to the measured pad face.
The ranked recommendation "replace the box contact primitives with the measured
pad face" was based on a 2× misreading. Measured effect of actually doing it:
transport error 4.966 mm (G0) → 4.279 mm (G1) at μ = 0.30 under the original
step trajectory, i.e. **0.69 mm, not the dominant term**.
(`evidence/20261208_gsh/BD_geometry_centering/`)

---

## A-02 — "Peak close force 0.55–1.76 N" is a per-manifold-point value

**Claim:** C2 PASS with "peak close force 0.55–1.76 N".

**Finding:** the report takes `norm(f[:3])` of a *single* contact and reports it
as the grasp force. The same grasp produces **up to 16 manifold points**; the
sum of their normal components is **20.0–38.7 N** at equilibrium and the
actuator force is **16.6–20.0 N**. The 1.76 N figure is one point out of sixteen.

**Consequence:** the inherited statement under-describes the clamp by roughly an
order of magnitude. Any "grip force is too small" inference drawn from it is
unsupported. Conversely, the same conflation in reverse — treating the sum of
normals as the gripper's rated output — is also wrong (Workstream C5).
The five quantities are kept separate in every GSH run:

| quantity | symbol | measured value (μ = 0.30, close cmd 0) |
|---|---|---|
| command | `ctrl[6]` | 0.000 (aperture 0 mm) |
| achieved aperture | `1000·qpos[6]` | 83.17 mm |
| actuator force | `actuator_force[6]` | 16.6–20.0 N |
| summed contact normal | Σ‖f_n‖ over 16 points | 20.0 N median, 38.7 N peak |
| max single manifold point | ‖f_n‖ | 1.74 N |

---

## A-03 — "16 contact pairs" are 16 manifold points, i.e. 4 face contacts

**Claim:** "16 contact pairs in every trial."

**Finding:** the two pads against two tray walls give four box-face contacts.
MuJoCo reports each box-face contact as a 4-point manifold. The 16 is four
physical contacts × four manifold points.

**Consequence:** contact *count* was used as an impression of rich contact.
Four face contacts is the correct physical description, and it is the pad's
20 mm height against a 44 mm wall that sets the moment arm — see A-05.

---

## A-04 — The whole closure sweep sat in the saturated-overclosure regime

**Claim:** closure swept over `{0.00, 0.02, 0.04}`, reported as a meaningful
closure axis, with "only full closure carries the tray".

**Finding:** the commanded quantity is the **pad aperture**, and it maps 1:1 to
millimetres (`aperture_mm = 1000 · qpos[6]`, verified over 0–100 mm). The tray
is 86 mm wide. Therefore:

| command | commanded aperture | overclosure vs 86 mm |
|---|---|---|
| 0.00 | 0 mm | 86 mm |
| 0.02 | 20 mm | 66 mm |
| 0.04 | 40 mm | 46 mm |

Every tested point asked the pads to close 46–86 mm *past* the object. The
servo saturates at its ±20 N forcerange and the pads end up ~2.8 mm inside the
walls. The regime where the pads just touch the walls (aperture ≈ 85–86 mm,
command 0.085–0.086) was **never sampled**.

Measured response across both regimes (`evidence/20261208_gsh/C_gripper/`):

| command | achieved aperture | overclosure | actuator force | Σ normal | penetration |
|---|---|---|---|---|---|
| 0.000 | 83.17 mm | 2.8 mm | 20.0 N | 38.7 N | 3.85 mm |
| 0.020 | 83.17 mm | 2.8 mm | 16.0 N | 29.9 N | 2.98 mm |
| 0.040 | 83.44 mm | 2.6 mm | 12.0 N | 21.0 N | 2.60 mm |
| 0.080 | 85.45 mm | 0.6 mm | 4.0 N | 3.0 N | 0.47 mm |
| 0.084 | 85.81 mm | 0.19 mm | 3.2 N | 1.0 N | 0.18 mm |
| 0.085 | 85.90 mm | 0.10 mm | 3.0 N | 0.5 N | 0.09 mm |
| 0.086 | 86.00 mm | 0.00 mm | 2.8 N | 0.0 N | 0.00 mm |

**Consequence, and a negative result:** "contact-limited closure" is *not* a
better policy in this model. At aperture 85.0–85.5 mm the grasp force collapses
to 0.5 N and the tray is **dropped** (lift height 0.01 mm in the C4 episode).
The reason is structural: the gripper is a position servo with kp = 200 N/m, so
the force available is `kp × (command − position)`. To reach 20 N the servo must
be commanded ~0.1 m past contact — i.e. the model can *only* clamp by saturating
into the object. This is a model defect, not a control choice, and it is
recorded as such rather than tuned away.

Reproduce: `python scripts/gsh_gripper.py` (C2/C3 sections).

---

## A-05 — The slip is impulsive, not continuous; the tray is not "decoupled"

**Claim:** "the tray slides inside the pinch, so it is decoupled from arm
motion … A −3 mm arm correction moved the tray 0.005 mm."

**Finding:** the tray is *rigidly* held most of the time. It moves relative to
the gripper only during the servo's acceleration transient, and then it stays.

Per-phase object-to-gripper change, μ = 0.30, DTC-CRM trajectory
(`T_E_O = inv(T_B_E) · T_B_O`, `evidence/20261208_gsh/A_baseline/`):

| phase | EE travel | object drift vs gripper | when it happens |
|---|---|---|---|
| close | 0.06 mm | 0.06 mm | — |
| lift | 116.5 mm | **2.63 mm** | first 0.5 s (acceleration + 19 mm overshoot) |
| hold 0.5 s | ~0 mm | **0.03 mm** | static, negligible |
| transport | 151.2 mm | **3.16 mm** | first ~0.2 s |
| transport settle | ~0 mm | 0.01 mm | static |

Static hold slip over 10 s of holding is **0.03–0.30 mm** and does not grow with
duration; the drift happens in the transient and then stops.

**Consequence:** the failure is a *dynamic* problem driven by the impulsive
joint-space step command, not a continuous friction-limited slide. The
"−3 mm correction moved the tray 0.005 mm" observation was taken while the tray
was blocked by the slot rim, so it demonstrates an environment contact
constraint, not a decoupled grasp. Reporting it as evidence of decoupling
conflates two different mechanisms.

---

## A-06 — The 7.12 mm transport error is not dominated by tracking error

**Finding:** with the tray grasped, the end effector reaches its commanded
waypoint to **0.02–0.28 mm** in the horizontal plane; the vertical error is
~1–4 mm because of joint `frictionloss=0.3` N·m against a soft servo. The
horizontal transport error is therefore almost entirely grasp-relative drift,
which the report's own `T_E_O` decomposition would have shown.

**Consequence:** the arm is not the limiting factor for a horizontal placement
metric, and "improve arm accuracy" is not the lever. This is the first half of
hypothesis H6 (Workstream H).

---

## A-07 — Cross-engine disagreement X-002 is partly a model-equivalence defect

**Claim:** Gazebo "pushes the tray away" under the same joint6 = 0 branch while
MuJoCo grips; registered as an open engine disagreement with "no engine declared
correct".

**Finding (static check, no simulation needed):** the two engines do not collide
the same finger geometry.

| | MuJoCo (`piper_x_gripper.xml`) | Gazebo (upstream URDF, used by `piper_x_gz.urdf.xacro`) |
|---|---|---|
| finger visual | `gripper_link1.stl`, `gripper_pad_v11.stl` | same meshes |
| finger **collision** | `contype=0` on both meshes; two **27 × 20 × 3 mm boxes** per finger | the **full `gripper_link1.stl` mesh** |
| coupling | equality `gripper_joint1 = 0.5·gripper`, `gripper_joint2 = −0.5·gripper` | `<mimic multiplier="0.5">`, `<mimic multiplier="-0.5">` |
| joint limits | 0…0.05 / −0.05…0 | 0…0.05 / −0.05…0 |

The kinematic coupling and limits **are** equivalent. The collision geometry
**is not**: Gazebo collides the whole 56 × 75 × 25 mm finger body, which can
push the tray away before the pad face ever makes contact.

**Consequence:** X-002 cannot be read as "the physics engines disagree". It is,
at least in part, a model non-equivalence that must be removed before any engine
comparison is meaningful. The correct status is **BLOCKED — models not
equivalent**, not "disagreement, open". This is a correction of the taxonomy,
not a resolution of the physics question.

---

## A-08 — The measured finger stroke does not justify widening the URDF limit

**Finding:** the model's aperture is exactly `0..100 mm`; the recorded stroke is
103.08 mm. The 3.08 mm difference is a **calibration/semantics** gap (what the
103.08 mm measurement refers to is not documented), not a reason to raise the
joint limit. Raising the limit would change the aperture-to-command map for
every downstream experiment.

**Consequence:** recorded as `PARAM-GRIP-STROKE`, still open. The GSH runs keep
the model's 100 mm map and report the aperture in millimetres, so a future
calibration can be applied as a scale without invalidating the results.

---

## What this audit does not change

The DTC-CRM report's core negative results stand and are reproduced:

- the measured tray is contacted and lifted (116.5 mm) and holds 0.5 s;
- the C4 transport fails the 0.4 mm allowance with the original trajectory
  (4.97–7.24 mm depending on the closure command);
- the 0.4 / 0.5 mm clearance ablation (0.4 mm enters, 0.5 mm jams) is a
  geometric result and is untouched;
- Gazebo's contact channel still publishes nothing;
- no claim of real-robot capability is made.

What changes is the **attribution**: the dominant, measured cause of the
transport error is the impulsive motion profile acting on a force-saturated
grasp, not a geometry that is 2× too large and not an inadequate clamp.
