# KIC G1.2 → GSH handoff

Status: offline update; no motion authority. X-002 remains with GSH.

## New since G1.1

- Image-level dedup is verified: 586 drops, 94 unique-state drops, zero native
  state mismatch. Static states exact; native timeline compressed by 19.53 s.
- Calibration solver validation now separates joint-radian and TCP-metre
  errors: 10-trial joint max 1.48e−3 rad, TCP max 2.79e−4 m; Huber robust;
  held-out 0.402 mm / 0.373 mrad.
- Bimanual 14-D data: per-arm FK partial, inter-arm extrinsic UNKNOWN,
  `1123-50` right arm inactive. Do not use a model-default inter-arm transform
  as physical.
- Gazebo arbitrary-state runtime still BLOCKED; no joint setter.

## Gripper/TCP

- Physical TCP 150 mm is a measured candidate (cell calibration), but it is not
  independently validated and does not select the 0.1425/0.1500/0.1065 set.
- The model opening is still command-based, zero closed gap; physical gap is
  unverified.
- `103.08 mm` remains AMBIGUOUS.
- Do not use synthetic solver results or K1 as contact validation.

## X-002

KIC has excluded a static-FK cause. Contact geometry, pad compliance, friction,
mimic handling and dynamics remain candidates for GSH. No engine is declared
correct.
