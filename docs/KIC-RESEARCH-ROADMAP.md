# KIC research roadmap

Task: `TASK-KIC-20261208-G1.1-G2R`  
This is a gated roadmap, not an authorization to run hardware.

## KIC Generation-2 — physical kinematic calibration

Entry conditions:

- recorder provenance and calibration for the target session;
- independent 6D pose observation set meeting the standard protocol;
- measured TCP and gripper geometry;
- authorized, safe pose set and separate hardware safety review;
- frozen calibration/validation split.

Work:

- physical joint sign and zero-offset verification;
- TCP and base/tool extrinsic identification;
- gripper gap/direction measurement;
- held-out pose validation;
- uncertainty and failure-case report.

Exit gate: held-out physical residual within a pre-registered tolerance, with
covariance-consistent errors. A low fit residual alone is not sufficient.

## KIC Generation-3 — dynamic consistency

Entry conditions: G2 calibration candidate accepted for a bounded device range;
command semantics and control mode documented.

Work:

- command/state timing and transport delay;
- trajectory alignment and tracking error;
- controller response and latency;
- dynamic Sim-to-Real comparison with held-out trajectories.

K3 remains BLOCKED until command semantics are independently established.
Replaying measured state is not command replay.

## KIC Generation-4 — generalized infrastructure

Entry conditions: G2/G3 evidence exists for at least one device; a second device
adapter is available.

Work:

- multi-DOF, multi-joint-type adapters;
- automatic calibration diagnostics;
- device capability detection;
- multi-arm frame consistency;
- reusable calibration protocols;
- continuous regression and Studio read-only diagnostics;
- versioned calibration evidence.

No large architecture rewrite or new repository is implied.

## Cross-programme interfaces

- **GSH:** static FK evidence cannot replace contact validation; X-002 remains
  with GSH.
- **OCM:** no object pose may be asserted from a model FK; independent
  observation protocol is mandatory.
- **DTC:** corrected 1127-20 units and lineage; no silent reuse of the old
  degree claim.

## Evidence rules

- Raw data stays read-only.
- Synthetic results are labelled synthetic.
- Candidate calibrations never auto-apply to production.
- Unresolved parameters remain UNKNOWN/BLOCKED.
- Thresholds are frozen before confirmatory runs.
- Post-merge regression is required after authorized merges.

---

## G1.2 update (2026-12-08)

- Historical lineage is now image-level verified: 586 dedup drops, 94 unique
  states, 0 native mismatch; native re-timing compresses the timeline by
  19.53 s.
- Bimanual 14-D data is per-arm FK partial; inter-arm extrinsic and
  synchronization remain unknown; `1123-50` is single-arm-dominant.
- Calibration solver is synthetic-validated with per-unit errors, covariance
  coverage, multi-start, robust loss and held-out residuals.
- Gazebo arbitrary-state runtime remains BLOCKED; no joint setter service or
  topic.
- A read-only diagnostic CLI/API is ready for Studio review; no Studio motion
  code was changed.
- Cross-robot contract/FK is tested with a synthetic mixed-DOF model; the real
  Gate-2 2-DOF model is tested when `xacro` is available.

G2 still requires a recorder manifest/calibration, independent 6D poses,
measured TCP/gripper geometry, and an authorized safe pose set. K2/K3 remain
BLOCKED.
