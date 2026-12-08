# KIC G1.2 → OCM handoff

Status: offline frames, uncertainty and observation protocol. No object pose is
verified.

## New since G1.1

- The 94 reference residual states are unique-state dedup drops, not mapping
  errors; static states are exact, but the native timeline is compressed by
  19.53 s (max 0.93 s per episode).
- 14-D bimanual per-arm FK is PARTIAL; inter-arm extrinsic and synchronization
  are UNKNOWN. `1123-50` right arm is inactive. Do not infer the relative base
  transform from the model.
- The G1.2 diagnostic CLI/API is ready for read-only Studio/OCM consumption.
- Solver validation separates joint-radian and TCP-metre errors; synthetic
  held-out 0.402 mm / 0.373 mrad.

## Independent observation requirements

- full 6D pose, not position-only or orientation-only;
- standard protocol: 20 poses, 0.5 mm / 2 mrad, ≥5 held-out;
- high-confidence: 50 poses, 0.2 mm / 1 mrad;
- known frame, clock, calibration revision and covariance;
- no model-generated FK as ground truth.

## Status

- K2 **BLOCKED**; no independent historical pose.
- TCP candidates 0.1425/0.1500/0.1065 m remain; 150 mm is a physical candidate
  but not independent validation.
- Physical calibration **NO**.
- Object grasp reference **UNKNOWN**.
