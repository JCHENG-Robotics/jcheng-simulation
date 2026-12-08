# KIC G1.1 → DTC handoff

Status: corrected historical interpretation, read-only. No DTC branch or
evidence was modified.

## Corrected interpretation

- `1127-20` arm columns are **RANGE_M100_100 normalized**, not degrees.
- The gripper is normalized 0..100 and inverted for this dataset (low raw =
  open, high = closed).
- The DTC field `release_state_deg` is misnamed: its values are raw normalized.
- DTC's "no sign convention physical" and "sim-to-real BLOCKED" conclusions are
  superseded; K1 now passes.
- The release-station cluster conclusion survives after unit correction:
  physical-degree median `[2.014, 85.855, −83.479, 84.416, 0.000, 15.949]`,
  RMS 1.15–7.24°.

## What DTC should reuse

- K1 canonical states for 1127-20 (`jcheng-learning/evidence/20261208_kic/1127-20-reconstruction`).
- The corrected release cluster (`dtc_release_pose_revalidation.json`).
- The KIC canonical state contract for any new replay.
- The exact residual analysis: 25,541/25,541 native states match in order,
  0 residual; 94 unique-state frames are dedup drops.

## What DTC must not reuse

- The old degree/mm interpretation.
- `release_state_deg` as a physical degree column.
- K1 as a physical pose ground truth (K2 remains BLOCKED).
- K1 as command replay (K3 remains BLOCKED).

## Affected DTC artifacts

`DTC-CRM-20261208-G1-REPORT.md`, `docs/DATASET-EPISODE-IDENTIFICATION.md`,
`scripts/dtc_ums1127_events.py` (`release_state_deg`),
`evidence/20261207_dtc/ums1127_20_events.json`, and the §N lineage in
`docs/DTC-20261206-G1-REPORT.md`. These are corrected by annotation in the KIC
impact report, not edited in the DTC branch.

## Boundary

Contact findings C2–C5 and X-002 are not revalidated by this unit correction.
GSH owns the contact/dynamics question.
