# KIC G1.1 → OCM handoff

Status: offline frames, uncertainty and observation protocol only. No object
pose is verified and no physical calibration is claimed.

## Frames and state

- Canonical state: `joint1..joint6` rad + `gripper` m, explicit calibration and
  model revisions in the candidate contract.
- `1127-20` mapping remains INFERRED. Its gripper direction is inverted
  (raw low = open).
- `link6`, `flange_link`, `gripper_base` and finger frames are structural.
- TCP candidates 0.1425 / 0.1500 / 0.1065 m remain unresolved; orientation-only
  observations cannot distinguish them.

## What OCM may use

- K1-reconstructed `1127-20` trajectories as motion/state reference, labelled
  K1 RECONSTRUCTION ONLY.
- The canonical contract and observation record schema for future independent
  observations.
- The synthetic observability results to design an observation set.

## What OCM must not do

- Convert a model FK pose into an "observed" object pose.
- Use K1 reconstruction as K2 independent validation.
- Treat the model gripper gap as a physical jaw gap.
- Assume a TCP candidate is physical truth.
- Use position-only or orientation-only observations as a complete K2 set.

## Observation protocol

`docs/KIC-G2-INDEPENDENT-OBSERVATION-PROTOCOL.md` defines the required fields,
independence rules, three protocol sizes and failure criteria. Standard
protocol: 20 independent 6D poses, 0.5 mm / 2 mrad, ≥5 held-out poses.
High-confidence: 50 poses, 0.2 mm / 1 mrad.

Synthetic information results show 6-pose minimal is insufficient for mm-level
TCP (22.8 mm worst parameter sigma); position-only is rank 8 and
orientation-only rank 4.

## Status

- K2: **BLOCKED** — no independent historical pose.
- Physical calibration: **NO**.
- Object grasp reference: **UNKNOWN**.
