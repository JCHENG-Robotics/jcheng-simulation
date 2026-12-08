# C5-BLOCKER-ANALYSIS

**Task:** GSH-20261208-G1 · Workstream I3
**Trigger:** C4 transport did not reach the 0.4 mm allowance with a deployable
configuration, so C5 (insertion) was not re-developed. This document is the
input OCM Generation-1 asked for.

```
OFFLINE ONLY / SIMULATION RESULTS ONLY
REAL-ROBOT SAFETY VERIFIED = NO
DEPLOYMENT READY          = NO
```

---

## 1. Remaining translation error

| configuration | median | mean | max | level D pass |
|---|---|---|---|---|
| frozen DTC-CRM baseline (B0) | 7.364 mm | 7.176 mm | 12.865 mm | 0/16 |
| best deployable (B8: original pads, minimum-jerk lift + transport) | **1.076 mm** | 1.077 mm | 1.601 mm | 0/16 |
| oracle pre-grasp centering (B10, not deployable) | 0.028 mm | 0.028 mm | 0.028 mm | 16/16 |

Held-out scenario set, 16 scenarios, μ ∈ {0.22, 0.38}, grasp offsets
x ∈ {±0.6, ±1.6} mm, y ∈ {0.30, 0.45} mm. Paired median difference for B8 vs B0:
−5.82 mm, 95 % CI [−10.57, −2.31], Cliff's δ = −0.75.

**What the remaining 1.08 mm is:** the pre-grasp centering offset.
`corr(|offset|, residual) = 0.9984`; median |offset| 1.10 mm vs median residual
1.076 mm. It is not slip, not friction, not tracking error.

## 2. Remaining orientation error

Rotation drift over the transport is **0.006–0.027°** (smooth profile) and
0.38–1.24° (impulsive profile). Orientation is not a blocker for a
0.5 mm/side clearance at these magnitudes; the translation term dominates by two
orders of magnitude.

## 3. Remaining slip

| phase | impulsive (DTC-CRM) | smooth |
|---|---|---|
| lift | 2.63 mm | 0.16 mm |
| transport | 3.16 mm | 0.26 mm |
| static hold, 10 s | 0.564 mm | 0.550 mm |

Static slip **is** a blocker for long holds. It accumulates at ≈56 µm/s, so
0.55–0.56 mm after 10 s exceeds the 0.4 mm placement allowance after roughly
7 s. The transport slip of 0.26 mm is also at the same order as the allowance
and is not negligible in the worst case: it consumes most of the budget on its
own if the centering offset is also present. Centering alone therefore does not
preserve the insertion tolerance across a long static hold.

## 4. Parameter uncertainty

| parameter | status | effect on the claim |
|---|---|---|
| pad thickness | ASSUMED 3.0 mm | pad model is "measured face, assumed body" |
| pad mounting offset | UNKNOWN | contact band position on the wall is not measured |
| pad corner radius | UNKNOWN | no lead-in effect is modelled for the real pad |
| friction | 0.15–0.60 literature bracket | only the bracket is claimed; under a smooth profile friction changed the residual by < 0.02 mm, so the transport conclusion is insensitive to it, but the *grasp success* boundary is not |
| gripper kp | model 200 N/m, implausible | clamp force is a model artefact; no force claim survives |
| finger stroke | 100 mm model vs 103.08 mm recorded | 3.08 mm of unresolved calibration |
| arm joint friction | 0.3 N·m | produces 1–4 mm vertical error; horizontal metrics unaffected |

## 5. Need for object-centric feedback

Required, and for a specific reason: the residual is the *pre-grasp* centering
offset, so the feedback that would help is an estimate of the object pose
**before closure**, not during transport.

Quantitative requirement implied by the data: to reach level D (0.4 mm) with a
0.26 mm transport drift already present, the pre-grasp offset must be known and
corrected to better than ~0.14 mm. No estimator of that accuracy exists in this
ecosystem.

If the intent is instead to *interrupt* a slip, the slip completes in 0.2–0.5 s,
so the estimate must arrive at ≥ 5 Hz with < 100 ms decision latency. That is
a harder requirement than pre-grasp centering and buys less.

## 6. Need for mechanical redesign

**Supported as a robustness measure, not as an accuracy measure.**

Measured: a 20° V insert raises grasp success across a 0–3 mm closing-axis
offset grid from 1/5 to 5/5 and caps the closure-induced push at 6.2 mm instead
of 42 mm. Under an already-smooth motion it *costs* accuracy (3.30 mm vs
0.017 mm at 1 mm offset).

So a mechanical lead-in would reduce the chance of a total grasp loss — the
dominant failure mode at the closing-axis offset boundary — but it is not the
route to 0.4 mm. The route to 0.4 mm is centering accuracy.

## 7. Applicable recovery limitation

Measured failure map:

| condition | arm-motion recovery |
|---|---|
| slip < 3 mm inside an intact grasp | possible **if** the offset is observed; arm authority is real (T_E_O drifts ≈56 µm/s in a static hold, EE accurate to 0.02–0.28 mm) |
| one finger missed the object at closure | **not possible** — the tray has been pushed 38–45 mm; the grasp must be re-established |
| object in rim contact before seating | **not possible** until the object is clear; this is the DTC-CRM "−3 mm moved 0.005 mm" case |

Reactive drift control (T4) was measured and **did not beat** the proactive
smooth profile (2.740 mm vs 2.756 mm at the same speed; both far behind the
0.028 mm of a smooth lift). Reactive control reacts after the offset exists.

## 8. What C5 needs that does not exist yet

1. a pre-grasp centering estimate accurate to ~0.15 mm, or a mechanical
   equivalent that reliably centres the grasp;
2. a re-validated C4 seat stage (this campaign measured transport only — the
   vertical error is 1–4 mm and the seat stage was not re-run);
3. confirmation that the 0.4 mm geometric entry limit survives the real tray
   corner radius, which is UNKNOWN;
4. a decision on whether the 0.4 mm allowance is itself verified, which it is
   not — it is a model-conditioned probe result from DTC-CRM, inherited.

**Verdict: C5 is blocked on pre-grasp centering accuracy, not on grasp
stability.** Grasp stability is now measured, explained and reduced.
