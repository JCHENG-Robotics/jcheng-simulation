# Assemble a KIC G2 bundle from recorded samples

Use the [bundle builder](../scripts/kic_build_observation_bundle.py) after
the robot-state and independent measurement exports have a shared session
clock. It copies the selected sample timestamps and measurement values from
the files whose SHA-256 is declared in the selection. The
[standard intake](KIC-G2-OBSERVATION-INTAKE.md) checks the assembled bundle
before the builder prints it.

## Source exports

Store the aligned exports as UTF-8 JSON. Keep the original evidence and the
clock transformation alongside them for provenance review.

| File | Required fields |
|---|---|
| Aligned robot state export | `schema` = `jcheng.kic.aligned_robot_states.v1`, `session_id`, `clock_domain`, `robot_identity`, `recorder_version`, and a `samples` array. Each sample has its nonnegative integer `index` and aligned `timestamp_ns`. Retain the recorded state fields for subsequent calibration. |
| Aligned independent measurement export | `schema` = `jcheng.kic.aligned_measurements.v1`, `session_id`, `clock_domain`, `measurement_device`, `frame_id`, `calibration_id`, `calibration_revision`, and a `samples` array. Each sample has its nonnegative integer `index`, aligned `timestamp_ns`, `independence_class`, `quality_flags`, position, orientation and covariance fields using the [observation format](KIC-G2-OBSERVATION-INTAKE.md). |

Source indices identify samples independently of their order in the export.
An export with duplicated indices, a different session or clock, or
inconsistent calibration or recorder metadata is rejected. The builder
treats these exports as already aligned and leaves clock estimation, spatial
calibration, source independence and physical accuracy to the capture and
review work.

## Select and assemble the pairs

Prepare a JSON selection with `schema` set to
`jcheng.kic.observation_selection.v1` and the same `dataset_id`, `session`
and `artifacts` records as the intake bundle. Point `robot_states` and
`independent_measurements` at the aligned JSON exports and record their
SHA-256 digests. Include the other four intake artifacts in the selection.
Replace `observations` and `split` with a `pairs` array. Each element
selects two source indices.

```json
{
  "observation_id": "obs-021",
  "pose_group_id": "pose-021",
  "partition": "held_out",
  "measurement_index": 170,
  "robot_state_index": 545,
  "synchronization_uncertainty_ns": 8000
}
```

Use `fit` or `held_out` as the partition. Provide the synchronization
uncertainty supported by the clock-alignment artifact. Position,
orientation, covariance and sample timestamps come only from the exports.
The selection supplies groups and pairing intent.

```bash
if bundle="$(python3 scripts/kic_build_observation_bundle.py capture/selection.json)"; then
  (set -o noclobber; printf '%s\n' "$bundle" > capture/evidence-bundle.json) &&
    python3 scripts/kic_admit_observations.py capture/evidence-bundle.json
fi
```

Keep the selection and generated bundle in the same directory so that their
relative evidence paths resolve identically. The example writes a new file
after successful assembly and preserves any previous bundle. A blocked selection exits 1,
writes the reason to stderr and emits no bundle content. A successful result
can be frozen with the existing intake workflow.

## Available capture evidence

The 1127-20 source directory contains recorder metadata for dataset shape and
statistics. The local recheck found no session recorder manifest,
MotorCalibration, clock-alignment export or independent pose export. The
manifest on the 2026-11-29 sibling capture has no established link to
1127-20. The 2026-11-30 cell-frame session has a separate calibration scope
and only four documented touch points for the cell-to-base measurement.
Its FK and touch-point records cannot supply the target session's independent
6D observations. [Prior evidence recovery][recovery] and
[cell-frame calibration][cell] describe the source boundaries.

The builder was run on the 1127-20 selection with the available reconstructed
state artifact. It returned `BLOCKED` because the independent measurements
export was missing and produced no bundle. The intake therefore still has
no historical fit or held-out observations for this session.

[recovery]: https://github.com/JCHENG-Robotics/jcheng-simulation/blob/33b18b54912f982fffe8271870f420458f47b6fe/docs/KIC-INDEPENDENT-EVIDENCE-RECOVERY.md
[cell]: https://github.com/JCHENG-Robotics/jcheng-perception/blob/adb0bb35b3e06dd58166097648a0e16032be9b4a/evidence/calibration_20261130_cell_frame/README.md
