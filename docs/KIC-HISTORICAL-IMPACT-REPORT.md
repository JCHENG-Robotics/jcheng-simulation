# KIC G1.1 — historical impact report

Task: `TASK-KIC-20261208-G1.1-G2R`  
Scope: search accessible JCHENG repositories and evidence for the DTC-CRM
`1127-20` degree/radian assumption. No historical report was silently edited.

## 1. Correction record

**Original claim (DTC-CRM, 2026-12-08):** the `1127-20` arm columns are degrees,
the gripper is millimetres, and no sign convention makes the trajectory
physical; the sim-to-real comparison is BLOCKED.

**Correction (KIC G1/G1.1):** the arm columns are the PiPER recorder's
`RANGE_M100_100` normalized values. The documented `MotorCalibration` mapping
makes 9,600 / 9,600 frames valid under the recorder envelope, 0 frames below the
base plane, and K1 passes. The 94 five-decimal "residual" states are 94 dropped
frames whose state is unique after the documented 586-frame image dedup; all
25,541 native states match in order with zero residual.

**Status:** the DTC historical interpretation is **SUPERSEDED**. Its contact
findings (C2–C5, X-002) are not affected by this unit correction and are not
revalidated here.

## 2. Impact classification

| Artifact | Classification | Reason / action |
|---|---|---|
| `DTC-CRM-20261208-G1-REPORT.md` §Historical data, lines 114–122 | **AFFECTED** | degree/mm claim and BLOCKED reason are wrong; correction recorded here and in the G1 report |
| `.worktrees/dtc-crm-sim/docs/DATASET-EPISODE-IDENTIFICATION.md` §1127-20 joint-convention, lines 157–177 | **SUPERSEDED** | the explicit "degrees" and "no sign convention physical" conclusions are superseded |
| `scripts/dtc_ums1127_events.py` field `release_state_deg` | **AFFECTED** | values are raw normalized, not degrees; cluster conclusion survives after mapping |
| `evidence/20261207_dtc/ums1127_20_events.json` | **AFFECTED** | same mislabeled field; raw event frames remain valid as data |
| DTC release-pose cluster (`median [1.34,-4.61,1.79,84.42,0,0.83]`) | **REVALIDATED** | physical-degree median is `[2.014,85.855,-83.479,84.416,0,15.949]`; RMS 1.15–7.24° |
| `.worktrees/dtc-crm-sim/docs/DTC-20261206-G1-REPORT.md` §N | **AFFECTED** | repeats the 1127-20 insertion-frame lineage; labels need the unit correction |
| `jcheng-learning/src/jcheng_learning/lerobot/own_real.py` | **POTENTIALLY_AFFECTED** | it accepts any matching 7-D PiPER raw dataset and applies the non-inverted gripper; `1127-20` needs the inverted profile |
| `1127`, `1127-merged-local`, `piper_20261127_*` datasets | **POTENTIALLY_AFFECTED** | same recorder schema but no recorder manifest; not re-run |
| `jcheng-learning/docs/data-collection-inventory.v1.json` | **AFFECTED (identity/metadata)** | assigns `1127*` to the dual-arm platform `JCR-MMR-003`; recorder units are not stated |
| `configs/m2/piper-x-own-real-v1.yaml` | **UNAFFECTED** | uses the canonical own-real dataset, not 1127-20 |
| `own-real-piper_x-20261129-000004` | **UNAFFECTED** | canonical SI; mapping already referenced the correct calibration |
| KIC G1 reference mapping/FK/cross-engine evidence | **UNAFFECTED** | independent of the DTC degree hypothesis |
| KIC G1 benchmark suites | **UNAFFECTED** | consume G1 evidence, not the DTC degree claim |
| `jcheng-system` runtime profiles | **UNAFFECTED** | no 1127 data path; no change made |
| Bimanual `1119`, `1123-50`, `1124-100` | **UNKNOWN** | separate 14-D schema; no unit/sign/zero audit in this task |
| Any model checkpoint trained on 1127-20 | **NONE FOUND** | no training config in the accessible learning repo references 1127 |

## 3. Revalidated release cluster

The DTC field `release_state_deg` was mapped through:

`degree = lower + (raw + 100) / 200 * (upper - lower)`

| Quantity | Raw field | Physical degrees |
|---|---:|---:|
| J1 | 1.343 | 2.014 |
| J2 | −4.606 | 85.855 |
| J3 | 1.790 | −83.479 |
| J4 | 84.416 | 84.416 |
| J5 | 0.000 | 0.000 |
| J6 | 0.825 | 15.949 |
| per-episode RMS range | 1.18–8.34 | 1.15–7.24 |

The 20 releases still form one kinematic station cluster. That conclusion is
**REVALIDATED**; the numeric values and the unit label are **AFFECTED**.

Evidence: `jcheng-learning/evidence/20261208_kic/dtc_release_pose_revalidation.json`.

## 4. What was not changed

- No DTC branch, report, script or evidence file was edited.
- No training config, checkpoint, benchmark result or system profile was
  rewritten.
- No historical report was deleted or silently corrected. The original claims
  remain in their original branches with this correction recorded separately.
- Only G1/G1.1 evidence and new KIC code were added.

## 5. Follow-up

1. DTC should use the corrected canonical units if it re-runs any 1127-20
   trajectory comparison.
2. The learning importer should require an explicit gripper-direction profile
   for raw datasets without a recorder manifest.
3. The dataset inventory identity assignment should be corrected in a separate
   reviewed change; it is outside KIC's kinematic scope.
4. Bimanual 1119/1123-50/1124-100 remain UNKNOWN until an explicit audit.
