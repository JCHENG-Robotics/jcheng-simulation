# GSH — grasp stability hardening (Generation 1)

GSH-20261208-G1 studies why the PiPER X twin loses object pose while carrying the
measured tray, after DTC-CRM measured a 7.12 mm C4 arrival error against a 0.4 mm
allowance.

Start here:

* [`../GSH-20261208-G1-REPORT.md`](../GSH-20261208-G1-REPORT.md) — full report,
  sections A–P, and the capability assessment.
* [`../GSH-DTC-CRM-AUDIT.md`](../GSH-DTC-CRM-AUDIT.md) — the seven inherited
  baseline claims that did not survive re-measurement.
* [`../C5-BLOCKER-ANALYSIS.md`](../C5-BLOCKER-ANALYSIS.md) — why C5 is blocked on
  centering rather than on grasp stability.
* [`../GSH-TO-OCM-HANDOFF.md`](../GSH-TO-OCM-HANDOFF.md) — what object-centric
  manipulation may and may not assume from this model.

## What changed, in one paragraph

The tray is not sliding in the gripper. It is displaced by the arm's own step
response in the first few hundred milliseconds of each move and then stays put;
static hold does not creep. Replacing the joint-space step command with a
minimum-jerk Cartesian trajectory reduced the held-out median transport error
from 7.36 mm to 1.08 mm. What remains is the pre-grasp centering offset
(correlation 0.998 with the residual), not slip. The measured pad face is worth
0.69 mm; the trajectory is worth 6.3 mm.

## Evidence

`evidence/20261208_gsh/`

| directory | contents |
|---|---|
| `A_baseline/` | baseline grid, grip response curve, per-trial logs (`.json.gz`) |
| `C_gripper/` | aperture mapping, force chain in both closure regimes, closure policies |
| `E_static/` | hold durations, friction combination semantics, friction × clamp |
| `F_transport/` | T0/T2/T3/T3-smooth/T4 with realised motion statistics |
| `BD_geometry_centering/` | model audit, variant validity, offset grids, centering policies |
| `G_selfcentering/` | virtual self-centering offset table and smooth cross-check |
| `H_ablation/` | `H1_protocol.json` (SHA-256) + 240 development and 32 held-out runs |
| `H2_confirmatory_block2/` | `H2_protocol.json` (SHA-256) + 64 deployable-candidate runs |

The two `*_protocol.json` files are written before their runs and hash their own
content, so "the protocol predates the results" is checkable.

## Reproduce

```bash
python -m venv ~/.venvs/gsh-mujoco
~/.venvs/gsh-mujoco/bin/pip install mujoco==3.3.7 numpy scipy
bash scripts/install_piper_x_mujoco_assets.sh   # URDF overlay; see README

python scripts/gsh_baseline.py      --out evidence/20261208_gsh
python scripts/gsh_gripper.py       --out evidence/20261208_gsh
python scripts/gsh_static.py        --out evidence/20261208_gsh
python scripts/gsh_transport.py     --out evidence/20261208_gsh
python scripts/gsh_geometry.py      --out evidence/20261208_gsh
python scripts/gsh_selfcentering.py --out evidence/20261208_gsh
python scripts/gsh_ablation.py      --out evidence/20261208_gsh
python scripts/gsh_confirm2.py      --out evidence/20261208_gsh
```

All are offline. `scripts/gsh_lab.py` is the shared scene builder, logger and
phase driver. Each result records `scene_fingerprint`; the scene XML is
regenerated deterministically from that fingerprint and is not committed, so the
evidence directory stays small.

## C5 measured-pocket continuation

The C5 runner takes the B9 cases that met the preceding holdout's carry
criteria. It reruns each carry with the DTC-CRM pocket already in the scene
and continues in the same MuJoCo state. It checks tray-to-rim contacts during
approach, then checks floor support and alignment before release and after
retreat. The fixture has a 129 × 87 mm opening and 4.89 mm pocket depth.
Its 160 × 125 mm outer envelope is the DTC-CRM modelling assumption.

~~~bash
protocol_sha256="$(python scripts/gsh_c5.py --holdout /path/to/holdout-report.json --out /path/to/c5)"
python scripts/gsh_c5.py --out /path/to/c5 --protocol-sha256 "$protocol_sha256"
~~~

The first command freezes the cases, fixture, and procedure. The second
records a centred and a 2 mm offset kinematic contact control, each dynamic
episode, and the results by stage. The control records the first active
contact by fixture geometry. The dynamic runner uses the nominal DTC-CRM
waypoints and records a seat only with active floor support, floor-height
error within 0.8 mm, and lateral error within 0.4 mm.

For a paired descent evaluation, pass the original C5 report as the baseline
when freezing each comparison. The vertical mode uses a 1.2 s minimum-jerk
trajectory for each descent segment. Its fixed XY and orientation references
come from the simulated C4 arrival pose, and its target heights come from the
DTC-CRM waypoints. The floor-stop mode uses the same trajectory and holds the current
joint positions on the first active pocket-floor contact during seating.
The simulated contact signal, 500 ms verification hold, depth and lateral
checks, and release and retreat checks are recorded in the evidence.

~~~bash
protocol_sha256="$(python scripts/gsh_c5.py --holdout /path/to/holdout-report.json \
    --baseline-c5 /path/to/nominal/c5-report.json --descent vertical --out /path/to/vertical)"
python scripts/gsh_c5.py --out /path/to/vertical --protocol-sha256 "$protocol_sha256"
~~~

Freeze the floor-stop mode with the same inputs and a separate output
directory by selecting the floor_stop descent.

The xy_feedback descent keeps the vertical motion and adds bounded
proportional-integral corrections based on simulated end-effector XY
kinematics. A damped arm Jacobian maps the XY correction to joint
targets with zero requested Z and rotation correction. The original
joint and actuator limits and the measured-pocket seat checks apply.
The frozen protocol records the gains and bounds. Feedback runs through
seat verification, and release holds the last applied joint target.

The xy_pitch_feedback descent adds the world-Y component of end-effector
orientation error to the same XY loop. The C4 arrival orientation supplies
the reference, and the protocol freezes the pitch gains and correction
bounds. Select this mode with --trace-pocket to compare the pose and
contact sequence with a matched XY-only run.

With xy_pitch_feedback, --seat-roll-feedback freezes an additional world-X
orientation correction from seating through verification. Its reference is
the tool orientation at the end of the rim-free pre-insertion settle. The
proportional and integral gains are 3 and 12 per second, with limits of
0.25 degrees on the integral and 0.30 degrees on the correction. The
existing damped Jacobian, joint limits and release checks apply.

For an independent end-to-end evaluation, freeze with --case-grid and a
JSON object containing a cases array. Each case has a B9 numeric ID and
the x_mm, y_mm, and friction values. This input freezes every declared case,
including any case that will later fail the same-run C4 check. An explicit
grid built for holdout use should be checked against prior scenario tuples
before it is frozen. For a paired seat-verification duration experiment,
use the same grid and pass the earlier report with --baseline-c5. Set
--verify-seat-steps when freezing the new arm. The measured-pocket model uses
1 ms steps, and the default is 500 steps. The release phase retains its
500-step hold and the same retreat and acceptance checks apply.

With xy_pitch_feedback, --pre-insertion-x-offset-mm freezes a signed world X
shift of up to 0.10 mm from the C4 arrival reference. The motion targets and
feedback share this shifted reference through seat verification. The shift
starts after C4 and the default is 0.0 mm.

For a fixture-position perturbation, --fixture-x-offset-mm freezes a signed
world X translation of the whole pocket by up to 0.10 mm. Seat checks and
kinematic contact controls use the translated pocket center. The C4 scoring
reference and both descent motion references continue to use the nominal
transport program and its C4 arrival pose.

With xy_pitch_feedback, --reference-observation-x-bias-mm freezes a
one-time signed world X bias in the C4 arrival observation used to
initialize the shared motion and feedback reference. It adds to any
pre-insertion compensation, within the same ±0.10 mm combined range.
Online feedback measurements and the actual-geometry seat checks still
use their original simulated state.

Add the --trace-pocket option when freezing a replay to record one sample
per physics step from C4 settling through seat verification. Each compressed
trace includes the simulated world positions of the tray and link6, the
world orientation of link6, the tray pose relative to link6, and active
contacts with the named rim and floor geometries. The trace analyzer checks
the new case results against the original report, aligns the pose changes
with first contact, and checks the vector decomposition of the tray's world
displacement into tool translation, tool rotation, and relative translation.

~~~bash
python scripts/analyze_gsh_c5_trace.py --run-dir /path/to/trace-replay \
    --baseline /path/to/original/c5-report.json --out /path/to/trace-replay/contact-analysis.json
~~~

For a frozen holdout with per-step traces, use its recorded verification
manifest digest to analyze every case at a given signed X. The holdout
analyzer reports signed world-axis displacement through floor contact and
the final exit from rim contact. It compares each Y level to the requested
reference Y at the same friction and reports the last 100 ms of verification.

~~~bash
python scripts/analyze_gsh_c5_holdout.py --run-dir /path/to/holdout \
    --manifest-sha256 "$holdout_manifest_sha256" --x-mm -0.35 --reference-y-mm 0.24 \
    --out /path/to/edge-analysis.json
~~~

## Status

```
OFFLINE ONLY / SIMULATION ONLY
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

C4 levels A and B are met by a deployable configuration on held-out scenarios;
level D (0.4 mm) is not, and is reached only with simulator ground truth.
The [C5 seating review](GSH-C5-SEATING-REVIEW.md) records the later paired
measured-pocket cases and their replay commands.
