# GSH → OCM handoff

**From:** GSH-20261208-G1 (grasp stability hardening)
**To:** OCM Generation-1 (object-centric manipulation)
**Status:** input, not a specification. No field here is approved for a public
cross-repository contract; anything that needs one goes through the existing
architecture review.

```
OFFLINE ONLY / SIMULATION RESULTS ONLY
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

---

## 1. Recommended validated grasp model

There is **no calibrated grasp model**. What exists is a *validated simulation
configuration*, and it is validated only in the sense that its behaviour is
reproducible and its parameters are declared:

| element | value | provenance |
|---|---|---|
| pad contact face | two 27 × 20 × 3 mm boxes per finger (54 × 20 mm effective) | checked in (G0); MuJoCo `size` is half-extent |
| measured-face variant | 55.25 × 20.85 × 3 mm | face MEASURED, thickness ASSUMED from the v1.1 STL, mounting offset UNKNOWN |
| pad friction (effective) | 1.0 sliding on the pad geom; the tray geom's value is ignored because the pad has `priority="1"` | measured (E4) |
| effective friction bracket studied | 0.15 … 0.60 | literature bracket, not a material measurement |
| clamp | position servo kp = 200 N/m, saturated at ±20 N | model; **not** a hardware rating |
| achieved aperture in a grasp | 83.2–85.0 mm against an 86 mm tray | measured |
| pad penetration at equilibrium | 0.5–3.9 mm depending on closure command | measured |

**Recommendation to OCM:** treat "grasp force" as **unavailable**. Treat "grasp
established" as a boolean derived from contact presence, not from the command.
Do not consume a numeric clamp force from this model as if it were calibrated.

## 2. Remaining slip envelope

Object-to-gripper relative displacement (T_E_O change), μ = 0.30, 154 mm carry:

| configuration | lift phase | transport phase | static hold 10 s |
|---|---|---|---|
| DTC-CRM trajectory (joint-space step) | 2.63 mm | 3.16 mm | 0.564 mm |
| minimum-jerk lift + minimum-jerk transport | 0.16 mm | 0.26 mm | 0.550 mm |

Interpretation for OCM: static hold is **not** drift-free. It creeps at an
approximately constant ≈56 µm/s in both profiles, reaching 0.55–0.56 mm after
10 s and passing the 0.4 mm allowance after roughly 7 s. That creep is
friction-flat, unlike the transport residual, so it is a separate watch item.
The dynamic envelope still dominates: a smooth profile gives sub-0.3 mm
relative drift per move, while step commands must budget 3–6 mm.

Slip is **irreversible**: once acquired it is not recovered by continuing the
motion, and there is no evidence of elastic recovery.

## 3. Required object pose accuracy

The task target is the measured 129 × 87 mm slot against a 128 × 86 mm tray:
**0.5 mm clearance per side**, and a geometric probe puts the entry limit at
**0.4 mm** (0.4 mm enters, 0.5 mm jams — inherited from DTC-CRM and not
re-tested here).

Budget implied by this campaign, on the horizontal plane:

| term | measured value | source |
|---|---|---|
| end-effector horizontal tracking | 0.02–0.28 mm | A/F |
| object-to-gripper drift, smooth profile | 0.16–0.26 mm | F |
| object-to-gripper drift, step profile | 2.6–3.2 mm | A/F |
| resulting C4 transport error, smooth | 0.03–0.25 mm | F |
| resulting C4 transport error, step | 2.7–5.0 mm (4.97 at nominal) | A/F |

So: a **0.4 mm placement budget is achievable without any object observation**
if the motion is smooth. OCM feedback is therefore *not* required for the
transport error term. It becomes required for the terms this study could not
remove: grasp-selection error at the pick (see §4) and any disturbance the
planner did not model.

## 4. Required observation rate — only where there is evidence

Slip is acquired within the **first 0.2–0.5 s** of a motion transient and is
then static. That gives one evidence-based statement:

> If OCM intends to *interrupt* a slip event rather than prevent it by
> profile design, the T_E_O estimate must be available at **≥ 5 Hz** and the
> decision latency must be under ~100 ms, because the drift is complete within
> a few hundred milliseconds.

There is **no experimental basis** for a rate requirement in the static regime:
static slip reaches 0.55–0.56 mm over 10 s (≈56 µm/s), so a long hold needs either a shorter hold or a re-seat; any observation rate above ~1 Hz is still sufficient to detect it
there. No number is claimed beyond this.

## 5. Unobservable or uncertain states

| state | status |
|---|---|
| object world pose | observable **in simulation only** (privileged); no perception in this task |
| object-to-gripper transform T_E_O | computable in simulation; **not observed** by any sensor here |
| relative pose uncertainty | not quantified — no estimator exists |
| translational / rotational slip | measured offline from state; not available at runtime |
| contact symmetry (left/right force split) | **not logged per finger** in this campaign; only the sum over manifold points |
| grasp stability state | derived offline; no runtime detector |
| clamp force | not observable, not calibrated |
| pad thickness / mounting offset | UNKNOWN parameters, not states |

The `T4` controller in this campaign used T_E_O from the simulator. It is
labelled **ORACLE_DRIFT_SIGNAL** and must not be read as a perception result.

## 6. Control authority — observability is not controllability

The key distinction OCM must carry:

* **Authority is high when the grasp is intact.** With a stable grasp, T_E_O is
  drifting by ≈56 µm/s under static conditions, so a commanded end-effector
  delta is transmitted to the object essentially 1:1. Measured end-effector
  horizontal accuracy is 0.02–0.28 mm.
* **Authority is zero for a slip already taken.** Slip is a permanent offset in
  T_E_O. Correcting it requires *knowing* the offset and then moving the arm by
  the same amount; the arm can do that, but only with an observation.
* **Authority is zero when the object is externally constrained.** The DTC-CRM
  observation that a −3 mm arm correction moved the tray 0.005 mm was taken
  while the tray was in contact with the slot rim. That is an environment
  constraint, not a grasp property. OCM must distinguish "object did not follow
  the arm because the grasp slipped" from "object did not follow the arm
  because something else is holding it".

Consequence: object-centric feedback is **useful for offset estimation and
recovery**, not for making a soft grasp stiffer. No amount of arm motion
compensates a grasp that is not transmitting force.

## 7. Recovery eligibility

From the measured failure map:

| condition | recoverable by arm motion? |
|---|---|
| object slipped < 3 mm within an intact grasp | yes, if the offset is observed |
| one finger missed the object during closure | **no** — the grasp must be re-established; measured push 38–45 mm, grasp lost |
| object dropped | no; re-attempt from a known pose |
| object in rim contact before seating | no arm correction helps until the object is lifted clear |

The last row is the DTC-CRM `RECOVERY_INEFFECTIVE` case, re-attributed here:
the correction was applied against a blocked object.

## 8. C5 prerequisites

C5 (insertion) should not be attempted until all of the following hold **in the
same run**:

1. grasp established with contact present (boolean, from contact state);
2. static hold slip ≤ 0.5 mm over the intended hold;
3. object-to-gripper drift over the transport ≤ 0.5 mm;
4. C4 transport error ≤ 0.4 mm (level D) on the measured slot;
5. no rim contact before the seat stage.

This campaign reaches 1–4 on the measured fixture with a smooth profile at
μ = 0.30 (transport error 0.03–0.25 mm). It does **not** deliver 5, because C5
was not re-run: insertion was out of scope once the transport term was
explained. C5 readiness is therefore **PARTIAL — geometry and transport
prerequisites met in simulation, seating not re-validated**.

## 9. What OCM should not assume

* that the simulated clamp force is a hardware value;
* that the pad geometry is calibrated (thickness and mounting offset are not);
* that friction is known (literature bracket only);
* that any engine is authoritative (X-002 is blocked on model non-equivalence,
  not resolved);
* that a "self-centering" pad exists on the hardware — those are
  SIMULATION CONCEPTS, NOT HARDWARE VALIDATED;
* that sub-0.3 mm transport error implies a real insertion capability.
