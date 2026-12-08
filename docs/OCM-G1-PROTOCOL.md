# OCM Generation-1 offline experiment protocol

OCM-20261208-G1 tests a PiPER X tray carry in the DTC-CRM scene. This is an
L2 MuJoCo experiment under the inherited friction, contact and fixture
assumptions. The issued commands terminate in MuJoCo position servos in
the process that owns the model. No ROS, production connection, hardware
fallback, tray-movement command, or tray attachment is used.

## Objective and controls

The question is whether horizontal observed tray error can improve the final
tray pose after the same nominal 154.32 mm carry, and whether signed local
response changes near the slot. Oracle feedback uses MuJoCo tray/slot pose.
Rendered feedback uses two fixed oblique RGB-D images plus camera calibration
and known fiducial geometry. Both use a separately declared privileged
simulator contact-presence channel as a stop gate. Neither uses hidden contact
points to estimate object pose. Truth is recorded independently for scoring.
B0 tracks the original end-effector target, B1 carries a fixed transform from
one held RGB-D capture, B2 uses oracle state, B3 uses rendered vision, B4 adds
signed response gating to B2, and B5 adds signed response gating and one
bounded re-observation to B3.

All arms within a scenario share initialization, physical model, contact
interlock, transport profile, pass criteria, nominal correction window and
per-action limits. The smooth variant uses quintic time scaling of the same
joint-space endpoints, inspired by the GSH handoff. It is an OCM trajectory
factor with a distinct timing law, not the GSH Cartesian implementation.
B0 need not move once its flange error is within 0.4 mm. Holding occupies
unused ticks unless contact or loss stops the episode. B2/B3 differ in
observation information. The re-observation feature can also distinguish
B3/B5 when an image is missing.

## Frozen protocol

Development used nominal tagged renders on MuJoCo 3.3.7 and 3.17.0.
The versioned confirmatory table has ten deterministic paired cases, covering
position and friction changes and crossed smooth/step conditions for the three
x offsets. The held-out table has four distinct combinations. Both are run
on 3.17.0. Both tables, bounds, and all controller branches are declared in
`scripts/ocm_mujoco.py`. There are no post-hoc exclusions or randomized
replicates. For all cases report count, median, maximum, observed failure modes
and paired differences. The sample tables do not estimate a population rate.

Primary endpoint is the final horizontal distance between the realized
tray bottom origin and the opening center. A through D are 5, 2, 1,
and 0.4 mm, respectively, with retention required. Orientation error, planar
flange tracking error, relative translation, visibility, contact pairs, wall
latency and correction counts are secondary. Four correction intervals of
450 ms with a 2 mm per-command bound follow the matched carry. A single
re-observation can consume one interval. Signed response below 0.20 terminates
the applicable arms. No C5 completion is scored by this protocol.

## Frames and vision

All transforms are child to parent, right handed, with metres and radians.
B is the fixed base at W, E is the structural model `link6` frame, G is the
model `gripper_link` body, O is the tray bottom origin and S is the slot plate
base origin with XY at the opening center. E and G carry no physical TCP
calibration claim. Optical C uses x right, y down and z forward. A camera
uses 960×720, 41° vertical field of view, ideal pinhole, registered metric
depth and independent assumed extrinsics declared in the same protocol. Six
color-coded render-only spheres, three per body, have no collision or mass.
The image estimator back-projects marker pixels, fits known-radius spherical
surfaces and estimates a rigid transform. The uncertainty floor plus residual
is a bound used by the controller policy. It is not a calibrated confidence
interval. A snapshot contains the exact estimator inputs under the simulated
frame timestamp.

## Reproduction

Use Python with MuJoCo 3.17.0 and NumPy, a verified locally licensed
`agx_arm_urdf` asset link for the checked-in rjx XML, and EGL. The manifest
hashes each consumed mesh without publishing the asset. Each run creates a new
output directory. The command mode and result manifest preserve the backend,
source hashes and observation mode. Example commands from the repository root:

```sh
export MUJOCO_GL=egl
python scripts/ocm_mujoco.py nominal --controller B2 --out /tmp/ocm-oracle
python scripts/ocm_mujoco.py nominal --controller B3 --capture --out /tmp/ocm-vision
python scripts/ocm_mujoco.py response --out /tmp/ocm-response
python scripts/ocm_mujoco.py confirm --out /tmp/ocm-confirm
python scripts/ocm_mujoco.py heldout --out /tmp/ocm-heldout
python scripts/ocm_mujoco.py negative --out /tmp/ocm-negative
python scripts/ocm_mujoco.py c5 --out /tmp/ocm-c5-preflight
python scripts/ocm_mujoco.py check --out /tmp/ocm-vision
```
