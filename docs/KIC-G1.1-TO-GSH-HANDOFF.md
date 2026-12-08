# KIC G1.1 → GSH handoff

Status: offline evidence update. No motion authority, no physical calibration.

## What changed since G1

- The 94 reference "residual" states are explained: the native state sequence
  is an exact ordered subsequence of the raw mapped states; 586 frames were
  dropped by the documented image dedup, 94 of them with a unique state. There
  are **zero** mapping residuals at the state level.
- A synthetic calibration solver now exists for zero offsets/TCP/base
  translation, with covariance, gauge and outlier tests. It is not applied to
  the model or a controller.
- Identifiability is quantified: 16 signs, 26 offsets, base/TCP gauge, TCP
  candidate separations and sensitivity ranges are recorded.
- Gazebo runtime is reproducibly BLOCKED: the server exposes `set_pose`
  (`gz.msgs.Pose`) but no joint-state setter or joint command topic; Bullet
  Featherstone does not create mimic constraints.

## What GSH may use

- The static FK/MuJoCo/SDFormat consistency evidence from G1.
- The corrected canonical joint state and PiPER X limits.
- The candidate calibration tooling for **synthetic** experiments only.
- The uncertainty ranges as sensitivity bounds, not physical distributions.

## What GSH must not do

- Treat KIC numerical consistency as contact validation.
- Use the J4 −5° offset counterexample in a production model.
- Use the 25.4 mm physical closed-gap claim or 103.08 mm caliper value as
  verified.
- Widen a model limit to make contact/grasp pass.
- Use the candidate calibration as a real calibration without independent
  physical observations.

## X-002

Static FK agrees across URDF, MuJoCo and Gazebo's SDFormat conversion. The
remaining X-002 difference is contact/dynamics/geometry, not a fixed-base FK
difference. KIC does not declare an engine correct.
