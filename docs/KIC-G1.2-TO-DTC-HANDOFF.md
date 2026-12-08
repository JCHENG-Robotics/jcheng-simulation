# KIC G1.2 → DTC handoff

Status: corrected historical lineage and units. No DTC file was edited.

## Corrections/updates

- Image-level dedup reproduced: 26,127 raw → 25,541 kept; 586 drops; 492
  duplicate-state and 94 unique-state drops; all 51 native episode counts and
  state sequences match; sampled PNG pixel hashes match raw decoded frames.
- Static joint states are exact; the native timeline is re-timed and compressed
  by 19.53 s total. This is a temporal training-data effect, not a mapping
  error.
- DTC `release_state_deg` is raw normalized. Revalidated physical-degree release
  median is `[2.014, 85.855, -83.479, 84.416, 0.000, 15.949]`, RMS 1.15–7.24°.
- K1 remains PASS; K2/K3 remain BLOCKED.

## What DTC should reuse

- `image_dedup_audit.json`, `residual_analysis.json`,
  `dtc_release_pose_revalidation.json`.
- Corrected canonical states and the diagnostic CLI.
- The 94 unique-state drops as a temporal-loss caveat, not as mapping errors.

## What DTC must not do

- Use `release_state_deg` as physical degrees.
- Treat K1 as physical pose validation or command replay.
- Use the recovered 7-axis 16-DOF converter project as PiPER X provenance.
- Edit the original DTC evidence in place; use a correction/erratum.
