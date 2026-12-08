# KIC G2 offline observation intake

The intake checks a single recorded session against the evidence requirements
of the [standard independent-observation protocol](KIC-G2-INDEPENDENT-OBSERVATION-PROTOCOL.md).
It checks 20 eligible fit poses and at least five eligible held-out poses.
Each observation has a full 6D pose, a paired state sample and a stated timing
uncertainty. Both partitions use the same uncertainty bounds of 0.5 mm and
2 mrad at 1σ.

## Assemble a submission

When the aligned sample exports are available, use the
[source bundle builder](KIC-G2-OBSERVATION-SOURCES.md) to select records by
index and copy their measurement values into the bundle.

Place the JSON bundle alongside its evidence files. The top-level
`schema` is `jcheng.kic.observation_bundle.v1`.

| Field | Contents |
|---|---|
| `dataset_id` | Dataset identifier |
| `session` | `source_kind: recorded`, `session_id`, `robot_identity`, `recorder_version`, `measurement_device`, `calibration_id`, `calibration_revision`, `frame_id`, `clock_domain`, `ground_truth_provenance` and integer `pairing_tolerance_ns` |
| `artifacts` | `recorder_manifest`, `motor_calibration`, `robot_states`, `independent_measurements`, `measurement_calibration` and `clock_alignment`. Each has a `path` relative to the bundle directory and a `sha256` string in `sha256:<hex>` form. |
| `observations` | Selected observation records in the common session frame and clock specified below |
| `split` | Disjoint `fit` and `held_out` arrays of observation IDs covering the selected records |

Use the aligned session clock for both timestamps. The clock alignment file
should identify the source clocks, timestamp conversion and uncertainty. The
declared pairing tolerance must cover the absolute timestamp difference plus
the synchronization uncertainty for every pair. Keep adjacent frames from a
single observation under a common pose group, and submit one representative
pair per group.

Each selected record has this structure. The values below illustrate the
format.

```json
{
  "observation_id": "obs-021",
  "pose_group_id": "pose-021",
  "independence_class": "independent",
  "measurement_index": 170,
  "timestamp_ns": 200012000,
  "robot_state_reference": {"index": 545, "timestamp_ns": 200000000},
  "synchronization_uncertainty_ns": 8000,
  "observed_position_m": [0.12, 0.08, 0.20],
  "observed_orientation": {"xyzw": [0, 0, 0, 1]},
  "position_covariance_m2": 0.00000025,
  "orientation_covariance_rad2": 0.000004,
  "quality_flags": []
}
```

Position and orientation describe the measured tool in the declared reference
frame. Orientation can use an `xyzw` unit quaternion or a `matrix` with a
proper 3×3 rotation. A covariance scalar is isotropic variance. A covariance
matrix must be symmetric and positive definite. The square root of its
largest eigenvalue is the reported uncertainty bound used for admission.
An empty `quality_flags` list represents a cleared observation. The checker
rejects reused pose groups, measurement and robot-state indices or
timestamps, equivalent pose values, and overlapping split membership.

## Check and freeze the split

```bash
python3 scripts/kic_admit_observations.py evidence-bundle.json
python3 scripts/kic_admit_observations.py evidence-bundle.json --expect-freeze "$KIC_FROZEN_SHA256"
```

The first command prints a JSON report. Retain the reported
`freeze_sha256` before using the fit set and supply it as
`KIC_FROZEN_SHA256` for later checks. The digest binds the policy version,
manifest content, split membership and artifact digests. JSON whitespace and
object key order can change. Any changed record, array order, assignment or
artifact content fails the repeat check. The command writes its report to
stdout and reads evidence from the bundle directory. It returns 0 for intake
PASS, 1 for a blocked bundle and 2 for unreadable or invalid JSON or arguments.

The intake PASS covers record shape, declared independence, covariance,
pairing, separation and file integrity. Review the source artifacts to
establish their provenance and to confirm the sample indices and values.
The fit-set joint span, wrist orientation diversity, information rank,
candidate covariance and held-out residual tests belong to the subsequent
calibration review. Every intake report has `k2_acceptance: NOT_EVALUATED`
and `physical_calibration: NO`.

## 1127-20 status

The known historical export contains states with inferred mapping. The
recorded audit lacks a recorder manifest and MotorCalibration. The
[G1.2 evidence recovery audit][recovery] found no session-linked independent
synchronized 6D poses, measurement calibration and clock evidence for the
target session. The intake run on the available state artifact and an empty
observation set reported `BLOCKED`, with 0 fit and 0 held-out observations
and no freeze digest. K2 and K3 remain blocked.

[recovery]: https://github.com/JCHENG-Robotics/jcheng-simulation/blob/33b18b54912f982fffe8271870f420458f47b6fe/docs/KIC-INDEPENDENT-EVIDENCE-RECOVERY.md
