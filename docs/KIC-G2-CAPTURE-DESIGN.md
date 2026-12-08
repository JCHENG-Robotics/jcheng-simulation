# KIC G2 candidate pose design and capture handoff

The [design checker](../scripts/kic_check_capture_design.py) evaluates the
nominal joint poses for an independent measurement session. It uses the pinned
PiPER X reference model for the fixed-base model with six joint zero offsets
and three TCP translations. The report covers modeled joint limits, partition
counts, fit joint and tool orientation spans, and the rank and conditioning of
the fit information matrix.

## Offline design result

The reference design uses archived bus joint states from
`own-real-piper_x-20261129-000004`. One state per episode supplied 20 fit
and 5 held-out candidates across 25 episodes. The selection stayed inside the
reference joint limits and between the 5th and 95th percentiles of the
in-range historical samples per joint.
It began near the median and favored poses far from those already selected.
The held-out states also lie within the individual fit joint ranges.

| Nominal design measurement | Result |
|---|---:|
| Fit and held-out groups | 20 and 5 |
| Minimum span across fit joints | 0.445 rad |
| Largest orientation separation between fit poses | 2.220 rad |
| Fit information rank | 9 of 9 |
| Condition number after column normalization | 151.3 |
| Largest predicted joint-offset 1σ | 1.30 mrad |
| Largest predicted TCP-component 1σ | 0.320 mm |

The predicted sigmas assume measurement noise of 0.5 mm and 2 mrad at 1σ
and a nominal TCP offset of 150 mm. The [assessment JSON](../evidence/20261208_kic_g2_capture_design/assessment.json)
records the design and model fingerprints. The joint pose list stays in the
local capture workspace. The historical states only inform the nominal
design, and the information matrix uses only the fit groups.

## Evaluate a candidate design

Prepare a JSON object with `schema` set to
`jcheng.kic.capture_design.v1`. Its `poses` array contains one record per
candidate group. Use a unique `pose_group_id`, `partition` of `fit` or
`held_out`, and six `joint_positions_rad` in joint1 through joint6 order.
The checker rejects reused group IDs or reused nominal states across the
whole plan. The design digest binds the partitions, nominal joint values and
reference model. Keep any source references in the local design.

```bash
kic_model="${JCHENG_ASSET_ROOT:-$HOME/.local/share/jcheng/assets}/piper_x/agx_arm_urdf-680fa925/piper_x/urdf"
python3 scripts/kic_check_capture_design.py nominal-capture-design.json \
  --arm-urdf "$kic_model/piper_x_description.urdf" \
  --gripper-xacro "$kic_model/piper_x_with_gripper_description.xacro"
```

The command returns 0 for a nominal design that passes, 1 for a blocked
design and 2 for invalid input. The report's physical-capture field remains
`NOT_EVALUATED`. Review the real rig, fixture, tool, visibility, collision
clearances and transfers under the project's hardware workflow. Obtain
separate Owner/Operator approval for the actual session and rerun the checker
if the approved pose groups change.

## Collect and admit the session

1. Record the session ID, robot identity, recorder version and motor
   calibration. Capture paired bus-measured states and independent 6D tool
   measurements. Preserve the measurement frame, calibration revision, clock
   conversion, synchronization uncertainty and per-observation covariance.
   Apply the standard 0.5 mm and 2 mrad limits to the measured uncertainties.
2. Keep the fit and held-out group IDs declared in the approved design.
   Record quality flags for occlusion or bad pairing and keep the original
   evidence. Each eligible pose group supplies one representative pair.
3. Measure TCP and the open and closed jaw gaps, including the direction
   check. Record the actual control mode, command interface and initial
   conditions if the session will supply K3 evidence.
4. Assemble the [same-session source exports](KIC-G2-OBSERVATION-SOURCES.md),
   then run [G2 intake](KIC-G2-OBSERVATION-INTAKE.md) and retain its freeze
   digest before fitting. Fit the fixed-base model on the fit set and evaluate
   the frozen candidate on held-out measurements.
