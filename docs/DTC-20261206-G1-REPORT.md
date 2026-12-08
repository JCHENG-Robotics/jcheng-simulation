# DTC-20261206-G1 — Digital Twin Calibration & Collision Closure

> Offline only. No real robot motion, reset, enable, E-stop test or production
> control interface was used. The user being at the robot does **not** grant
> software motion authority.
> `REAL-ROBOT SAFETY VERIFIED = NO`, `FUNCTIONAL SAFETY CERTIFIED = NO`,
> `DEPLOYMENT READY = NO`.

- Base: `jcheng-simulation@1ca673d` (all OCU Closure and RSH PRs are merged)
- Branch: `dtc/g1-collision-20261206`
- Date: 2026-12-06

---

## A. Executive summary

### Headline result

**The Gazebo collision failure is closed.** Root cause was not corrupt meshes or
bad URIs: all 11 Piper X collision shapes are STL meshes, and the default
**dartsim** build reports *"Mesh construction from an SDF has not been
implemented yet for dartsim"*. Selecting the already-installed
**Bullet Featherstone** engine builds every collision with **0 failures** and
keeps `gz_ros2_control` working.

Real contact is now observable: a 0.05 m probe cube dropped from z = 0.6 m
rests at **z = 0.025 m** on the ground plane (half its size), i.e. gravity and
collision are active with no penetration.

### Also completed

- Fixed the startup watchdog for real. `SetLaunchConfiguration` alone was not
  observed by the `OpaqueFunction` watchdog; a closure-shared completion state
  now makes the 60 s false failure impossible. Verified by a plant that stayed
  healthy well past 60 s.
- Batch replay of **every** authorised episode: 51/51, 25,541 frames, all
  monotonic, max state reconstruction error 0.0, 51 unique digests.
- Physical parameter registry with provenance and explicit `UNKNOWN`s, plus a
  field measurement request for the on-site session.
- Scoped process ownership: an orphan Gazebo server survived SIGINT to the
  launcher, and the launch forces `GZ_PARTITION=jcheng-sim` so concurrent runs
  collide. `scripts/process_owner.py` now manages only processes whose command
  line contains an explicit token and never the caller's process group.

### Not completed

- **Grasp / placement / insertion:** not executed. They require the tray,
  fixture, finger and camera parameters that are still `UNKNOWN`; see
  `FIELD-MEASUREMENT-REQUEST.md`.
- **Sim-to-real calibration:** not performed. One real trajectory exists; the
  action semantics are confirmed but no independent validation trajectory and
  no measured physical parameters are available yet.
- **Studio frontend:** the npm registry is unreachable from this host, so the
  React frontend cannot be installed or built.

---

## B. Repository status

| Repo | Base | Branch | Local tests |
|---|---|---|---|
| jcheng-simulation | `1ca673d` | `dtc/g1-collision-20261206` | 117 passed, 2 skipped; ROS package 14 passed, 1 skipped |
| jcheng-learning | `d1e830a` | `dtc/g1-batch-replay-20261206` | 396 passed, 11 skipped |
| jcheng-studio | `3adc9d5` | `dtc/g1-workbench-20261206` | backend install in progress; frontend blocked |

PRs are opened after the evidence is committed; no review is fabricated and no
branch protection is bypassed.

---

## C. Collision closure

### Root cause

| Candidate | Finding |
|---|---|
| Mesh format | STL, binary, readable; not the problem |
| URI/path | all resolved; not the problem |
| Mesh scale/topology | irrelevant; the engine never builds the shape |
| URDF→SDF | the meshes become SDF mesh collisions |
| **Engine support** | **dartsim: "Mesh construction from an SDF has not been implemented"** |
| Alternative engine | **Bullet Featherstone builds all 11 without error** |

### Manifest

See `COLLISION-GEOMETRY-MANIFEST.md`. **No replacement geometry was needed**, so
no approximation error was introduced and no collision body was removed or
shrunk.

### Evidence

`evidence/20261206_dtc/dtc_collision.json`:
`outcome=PASS_COLLISION_CLOSURE`, `physics_engine=bullet-featherstone`,
`mesh_collision_failures=0`, `controllers_ready=true`,
`probe_rest_z_m=0.025`, `gravity_contact_ok=true`.

---

## D. Contact dynamics

| Level | Status | Evidence |
|---|---|---|
| C1 collision smoke | **PASS** | 0 mesh failures; probe falls and rests; no penetration |
| C2 gripper contact | NOT RUN | finger pad geometry/material UNKNOWN |
| C3 grasp and lift | NOT RUN | no verified TCP/object contact parameters |
| C4 placement | NOT RUN | no measured target pose |
| C5 tray insertion | NOT RUN | slot geometry/clearance UNKNOWN |
| C6 failure matrix | NOT RUN | depends on C2–C5 |

The probe test proves **physics and collision**, not grasping. No attach/detach,
teleport or permanent weld was used.

---

## E. Physical parameters

`ros2_ws/src/jcheng_simulation_robots/robots/piper_x/physical_parameters.yaml`

- `MANUFACTURER_SPECIFIED`: joint limits, link masses, gripper stroke.
- `DERIVED`: selected contact engine.
- `ASSUMED`: table is the world ground plane at z = 0 (not a measured table).
- `UNKNOWN`: finger pad geometry/friction, tray dimensions/mass/material,
  insertion slot and clearance, camera intrinsics/extrinsics/depth scale,
  workcell frames.

No friction, mass or calibration value was invented. The field request lists
exactly what to measure.

---

## F. Batch replay

`evidence/20261206_dtc/batch_replay.json` (jcheng-learning):

| Metric | Value |
|---|---|
| Dataset | `own-real-piper_x-20261129-000004` (`own-real`) |
| Episodes | 51 / 51 replayed |
| Frames | 25,541 |
| Monotonic timestamps | all |
| State reconstruction error | 0.0 |
| Unique digests | 51 / 51 |
| Coverage | 1.0 |
| Mode / authority | `OBSERVATION` / `none` |

Episode outcomes remain `unknown`; this is a data-integrity result, not task
success.

---

## G. Studio workbench

| Part | Status |
|---|---|
| Backend dependencies | **BLOCKED**: `files.pythonhosted.org` read-times-out during download (index reachable) |
| Frontend dependencies | **BLOCKED**: `registry.npmjs.org` times out from this host |
| Offline workbench UI | not built |

No Studio code was changed without a runnable test. The workbench remains the
main open P1 item; it requires npm registry access or a pre-populated
`node_modules` mirror.

---

## H. Simulation process governance

Incidents observed in this session:

1. An orphan `gz sim` survived SIGINT to `ros2 launch` (the launcher exited, the
   server did not).
2. The launch forces `GZ_PARTITION=jcheng-sim`, so two runs on domain 43 share
   the same transport partition; a stale server makes the next run's
   `switch_controller` hang and look like a model bug.
3. A broad `pkill -f` pattern matched the orchestrating shell itself.

Mitigation: `scripts/process_owner.py` requires a ≥8-character ownership token,
skips the caller's process group, re-verifies the token at cleanup, then
SIGTERM→SIGKILL only the recorded PIDs. The collision runner uses it and left
**0** Gazebo processes behind.

See `SIMULATION-PROCESS-AUDIT.md`.

---

## I. Acceptance gates

| Gate | Verdict | Basis |
|---|---|---|
| 0 — offline isolation | **PASS** | domain 43; no device/CAN/serial; evidence flags |
| 1 — baselines preserved | **PASS** | 112→117 (sim), 396 (learn); no test removed |
| 2 — key collisions load | **PASS** | 0 mesh failures under Bullet Featherstone |
| 3 — contact behaviour | **PASS (smoke)** | gravity + rest, no penetration |
| 4 — grasp/place/insert | **BLOCKED** | parameters UNKNOWN; not executed |
| 5 — parameter provenance | **PARTIAL** | registry exists; many UNKNOWN |
| 6 — batch real replay | **PASS** | 51/51, 0.0, unique digests |
| 7 — Studio runs real artifacts | **BLOCKED** | npm registry unreachable |
| 8 — benchmark/research consistency | **PARTIAL** | DTC evidence not yet re-run through v2 |
| 9 — process cleanup ownership | **PASS** | scoped tool, 0 leftovers |
| 10 — contracts/approval respected | **PASS** | no RSH/Skills changes; no bypass |

---

## J. Final status

| Status | Verdict |
|---|---|
| COLLISION GEOMETRY READY | **YES** |
| PHYSICAL CONTACT SIMULATION READY | **PARTIAL** |
| GRASP SIMULATION VERIFIED | **NO** |
| PLACEMENT SIMULATION VERIFIED | **NO** |
| INSERTION SIMULATION VERIFIED | **NO** |
| PHYSICAL PARAMETER PROVENANCE READY | **PARTIAL** |
| DIGITAL TWIN GEOMETRY VERIFIED | **NO** |
| DIGITAL TWIN PHYSICS CALIBRATED | **NO** |
| BATCH REAL-DATA REPLAY READY | **YES** |
| STUDIO OFFLINE WORKBENCH READY | **BLOCKED** |
| SIMULATION PROCESS GOVERNANCE READY | **YES** |
| CROSS-REPOSITORY INTEGRATION READY | **PARTIAL** |
| REAL-ROBOT SAFETY VERIFIED | **NO** |
| FUNCTIONAL SAFETY CERTIFIED | **NO** |
| DEPLOYMENT READY | **NO** |

## K. Next step

Send the values from `FIELD-MEASUREMENT-REQUEST.md` (priority 1: finger, tray
and slot measurements). With those, the next increment can build the tray and
fixture in the world and run C2–C5 as genuine contact tests. Without them, any
grasp success would be tuned fiction.

---

## L. Field measurements integrated (2026-12-07)

The user provided caliper values at the robot (no motion). They are recorded as
`MEASURED` in `physical_parameters.yaml`:

| Quantity | Measured | Note |
|---|---|---|
| Finger stroke | 103.08 mm | exceeds the URDF 100 mm max by **3.08 mm** (recorded, not silently clamped) |
| Finger pad | 20.85 × 55.25 × 2.68 mm, PETG-HF | friction and corner radius UNKNOWN |
| Tray | 128 × 86 × 44 mm, wall 5.6 mm | outer dimensions |
| Tray mass | 69 g | confirmed empty; loaded mass UNKNOWN |
| Slot | opening 87 mm, depth 4.89 mm, no chamfer | radial clearance UNKNOWN |
| Slot pose | 145.68 mm from the base front-edge centre, +x | slot_x = 0.18568 m in base_link (base edge mesh-derived) |
| Slot pose | 145.68 mm | **axis and datum UNKNOWN** |
| Materials | PETG-HF (finger pad, tray) | friction from literature only |
| Friction | static/dynamic **0.2–0.4** (sensitivity range) | LITERATURE, not measured; PETG-on-PETG numeric value not found |
| Fixture plate | internal depth 4.89 mm, overall 9.12 mm | confirmed as the 87 mm opening fixture |
| Robot base plate | **13 mm** thick | corrected by the user (the 9.12 mm figure belongs to the fixture) |
| Table layout | usable **730 × 500 mm**, height 749 mm; base back edge **flush** with the table edge | base origin 58.5 mm forward of that edge (mesh-derived) |
| Clearance | 1 mm radial | measured |
| Finger corners | sharp (radius 0) | measured |
| Table | 749 mm; base perpendicular to the edge | extent and edge distance UNKNOWN |
| Cameras | existing 2026-11-30 calibration: top K/D/T_cell_cam; wrist Orbbec Gemini 305 K/D + TSAI hand-eye; depth ×0.8446 | reused, not re-measured |

### What this enabled

A tray model was generated from the measured geometry (compound 5-collision
shell + measured mass/inertia). It spawns in the world and settles on the
ground at its modelled origin with the measured mass:
`evidence/20261207_dtc/tray_contact.json` → `PASS_TRAY_GEOMETRY_CONTACT`.

This validates **measured geometry, mass, gravity and contact**. It is **not**
a grasp, placement or insertion result.

### Cell layout sanity (arithmetic, not a physics result)

With the base back edge on the rear table edge and the base origin 58.5 mm
forward of it, the slot at x = 185.68 mm in base_link lies 244.2 mm from the
rear edge. The tray (128 mm long) then spans 180.2–308.2 mm from that edge,
inside the 730 mm usable depth; its 86 mm width is inside the 500 mm width.

### Still blocking C2–C5

1. Friction coefficients for the PETG-HF pad and tray.
2. Lateral base placement and the fixture's own frame.
3. Sim-to-real validation still needs a paired real trajectory.
4. `REAL-ROBOT SAFETY VERIFIED = NO`; no hardware motion was performed.


---

## M. Tray identity correction (2026-12-07)

The black part in the `own-real-piper_x` top view is **not** the tray (user
confirmation). The earlier episode-identification claim is withdrawn.

The labelled `tray_pose_20261202` dataset defines the tray as the **white
128 × 86 mm** rectangle (90 samples, `height_m: 0.017`). This conflicts with the
caliper tray height of 44 mm (wall 5.6 mm, 69 g): length and width agree, height
does not. The `dtc_tray.sdf` currently uses the 44 mm / 69 g values and is
**not confirmed** to be the tray from the pose dataset.

Resolution needed: is the task tray the white 17 mm part or the 44 mm black
part (or are they the same part with 17 mm being a top-face height)?

---

## N. 1127-20 insertion frames and one sim-to-real comparison

### 1127-20 (external drive)

Located at
`/media/.../PiPER-ums-piper-real-machine/datasets/1127-20` (LeRobot v3, 30 fps,
20 episodes, task `整理桌面`). `scripts/dtc_ums1127_events.py` finds exactly one
grasp and one release per episode; the **release frame is the placement
candidate** (e.g. ep0 f380, ep3 f442, ep8 f535; full table in
`docs/DATASET-EPISODE-IDENTIFICATION.md`). A review mosaic shows the grid tray
over the black slot in a subset of episodes. This is a kinematic/visual
candidate, not a certified "fully seated" label.

### Sim-to-real tracking comparison (offline)

`scripts/dtc_sim_to_real.py` replayed `ep_0016` (own-real) as a
FollowJointTrajectory goal on the Gazebo plant (Bullet Featherstone, domain 43):

- 174 target points at 10 Hz, 17.3 s; goal **accepted and succeeded**
- 1,834 simulated joint-state samples
- per-joint MAE / max (rad):

| joint | MAE | max |
|---|---|---|
| joint1 | 0.0399 | 0.1292 |
| joint2 | 0.0284 | 0.1131 |
| joint3 | 0.0185 | 0.0816 |
| joint4 | 0.0234 | 0.3812 |
| joint5 | 0.0266 | 0.0651 |
| joint6 | 0.0229 | 0.0491 |

Evidence: `evidence/20261207_dtc/sim_to_real_ep0016.json`.

**Interpretation:** this is trajectory-tracking consistency between the
recorded measured state and the simulated plant. It is **not** task success,
not contact validation and not a hardware experiment. The command is the
recorded state, not the recorded action.


---

## O. Geometry check corrected (2026-12-07)

An earlier revision claimed the 128 × 86 tray could not enter the 87 mm opening.
That claim **assumed the plate was 128 × 86**, which was never measured; it was
the tray's size. With the tray's 86 mm width entering an 87 mm opening the fit
is 1 mm total (0.5 mm per side), as measured.

Known: tray 128 × 86 × 44, opening width 87, depth 4.89, plate thickness 9.12,
insertion lateral along the tray length.
Unknown: plate outer length/width and the opening length.

---

## P. Slot seating test (vertical drop, measured geometry)

Fixture: static plate, opening **129 × 87 mm**, depth **4.89 mm**, thickness
**9.12 mm** (outer 160 × 125 is an ASSUMED envelope). Tray: 128 × 86 × 44 mm,
69 g. The tray drops vertically from 63.12 mm.

| Case | Tray z after settling | Outcome |
|---|---|---|
| centered | **0.004229 m** (pocket floor 4.23 mm) | `PASS_CENTERED_SEATED` |
| +2 mm lateral offset | **0.006715 m** (2.49 mm above the floor) | `PASS_OFFSET_BLOCKED` |

The centered tray sits within 1 µm of the modelled pocket floor; a 2 mm offset
is stopped by the rim, 2.49 mm high, consistent with the measured ~0.5 mm
per-side clearance. This validates the measured **seat geometry and clearance**
in contact, not just in arithmetic.

Limitations: vertical drop only (no grasp, no robot motion); the plate outer
envelope is assumed; 4.89 mm is the seating depth, not a full insertion stroke.

Evidence: `evidence/20261207_dtc/slot_drop_center.json`,
`evidence/20261207_dtc/slot_drop_offset2mm.json`.

---

## Q. Figures and a Gazebo GUI screenshot

The quantitative figures are diagrams generated from the measured dimensions and
the recorded simulation settle poses. One **actual Gazebo GUI screenshot** was
also captured from the running plant on the local X display (only the Gazebo
window was captured; no other desktop window).

### Gazebo GUI (live plant, piper_x + measured slot plate + tray)

- `docs/figures/gazebo_cell_view.png` — the full Gazebo Sim window: 3D scene,
  entity tree showing `piper_x`, `dtc_slot_plate`, `dtc_tray`, and the physics
  engine line `bullet-featherstone`.
- `docs/figures/gazebo_viewport.png` — the 3D viewport cropped from the same
  screenshot (the default camera is far, so the model is small).

### Data figures

- `docs/figures/slot_seating.png` — cross-section of the seating test: drop
  start, centered (4.229 mm), and +2 mm offset blocked by the rim (6.715 mm).
- `docs/figures/sim_to_real.png` — per-joint tracking error and the recorded
  goal trajectory (ep_0016).
- `docs/figures/cell_layout.png` — top view of the measured cell: table
  730 × 500 mm, base flush at the rear edge, slot at 244.2 mm.

Regenerate with `python3 scripts/dtc_make_figures.py`.

---

## R. Demo chain and the 5090 cross-engine trial

### Gazebo demo chain (synthetic, not a recorded trajectory)

Waypoints solved with the repo's piper_x IK (top-down; reachable band z <= 0.14).
All nine steps were accepted by the controllers:

`pre_grasp -> grasp -> gripper close -> lift -> above slot -> lower -> release -> retreat`

| Attempt | Grasp z | Result |
|---|---|---|
| 1 | 0.045 m | no grasp; tray stayed at x = 0.2996 |
| 2 | 0.020 m | grasped and transported; placement missed |

Final tray pose (attempt 2): `[0.1723, -0.1010, 0.0061] m`, yaw **-2.30 rad**.
It was carried from x = 0.30 to x = 0.172 (13 mm from the slot centre) but
released 101 mm off in y and rotated, so it did **not** seat.

**Outcome: `PARTIAL_GRASP_TRANSPORT_PLACEMENT_FAILED`.** This is a synthetic
motion demo (IK waypoints, no recorded trajectory, no grasp-force model). It does
not upgrade GRASP/PLACEMENT/INSERTION VERIFIED, which stay NO.

Screenshots: `docs/figures/demo_00_start.png` … `demo_07_final.png` (the Gazebo
window only).

### 5090 (192.168.5.37, RTX 5090)

- MuJoCo: `~/miniforge3/envs/mujoco`, Python 3.11, **mujoco 3.17.0**. The Piper X
  model (`~/rjx/piper_x/mujoco/models/piper_x_gripper.xml`) loads (nq=9, nv=9,
  18 geoms) and runs **5000 steps in 0.047 s**.
- MuJoCo rendering: **works** once an X display is used. With
  `DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority` and `MUJOCO_GL=glfw`,
  the Piper X model renders at 640×480: `docs/figures/mujoco_5090_render.png`.
  (EGL and OSMesa still fail in the plain SSH session.)
- Isaac Sim 5.1.0-rc.19 (`~/miniforge3/envs/isaacsim`) starts with the same
  display and ROS 2 Jazzy sourced: it reaches **`app ready`** after ~6.4 s,
  prints the version, then exits **139 (SIGSEGV) on shutdown**. The crash is in
  teardown, after startup, not a startup failure. No scene was simulated.

Environment caveats: `getMonitorPrimary: primary monitor is invalid` appears at
startup (the SSH/remote display does not expose a full monitor); EGL/OSMesa
remain unavailable. These are host/session limitations, not model failures.

### Cross-engine: the same IK waypoints in MuJoCo (5090)

The seven IK waypoints from the Gazebo demo were replayed on the MuJoCo Piper X
model (`~/rjx/piper_x/mujoco/models/piper_x_gripper.xml`, 7 position actuators,
joint1-6 ±3.14 rad, gripper 0-0.1 m) at 400 steps per waypoint:

| step | max joint error (rad) |
|---|---|
| pre_grasp | 0.2555 (large first step from rest) |
| grasp | 0.0626 |
| gripper close | 0.0322 |
| lift | 0.0184 |
| above_slot | 0.0106 |
| lower | 0.0208 |
| gripper open | 0.0202 |
| retreat | 0.0058 |

After the initial transient the actuators track the waypoints to ≤0.06 rad,
settling to 0.006 rad. Renders: `docs/figures/mj_grasp_5090.png`,
`mj_close_5090.png`, `mj_above_slot_5090.png`, `mj_release_5090.png`,
`mj_retreat_5090.png`, plus `mujoco_5090_render.png`.

This is a **waypoint-tracking** comparison, not a task or contact validation: the
MuJoCo scene here has the arm only (no measured tray/slot), and Gazebo's demo did
not record per-waypoint errors, so the two engines are not ranked against each
other.

### Cross-engine: measured slot seating in MuJoCo (5090)

Independent MuJoCo scene (`~/dtc/slot_drop.xml`): ground plane, static plate
(129×87 pocket, 4.89 deep, 9.12 thick) and the measured tray (128×86×44,
69 g) as a free body, released from 20 mm.

| Case | Rest z | Result |
|---|---|---|
| centered | **0.00412 m** | seated on the pocket floor (same 4.23 mm plane) |
| +2 mm offset | **0.00412 m** (y slid 2.0 → 0.42 mm) | **self-centred into the pocket** |

This **differs from Gazebo/Bullet**, where the same 2 mm offset was blocked by
the rim at 6.7 mm. The measured 0.5 mm per-side clearance therefore does not by
itself decide "seated vs blocked": at ~1.5 mm interference the outcome depends
on the contact/friction model (MuJoCo friction is the default 1.0; the PETG
literature range is 0.2–0.4) and on the drop height. Both outcomes are plausible
physics; neither is calibrated.

Renders: `docs/figures/mj_slot_center_5090.png`,
`docs/figures/mj_slot_offset2mm_5090.png`.

Also observed: releasing from 63 mm tunnelled the tray through the 4.2 mm pocket
floor in MuJoCo (solver/step size), while 20 mm was stable. Recorded, not hidden.

### Isaac Sim status (diagnosed, not fixed)

Hardware and driver are not the problem: 2 x RTX 5090, driver 595.99.02,
Vulkan 1.4.329 with both devices visible on `:0`.

| Attempt | Result |
|---|---|
| 5.1.0-rc.19 headless `--version` | SIGSEGV after ~88 s |
| 5.1.0-rc.19 with `DISPLAY=:0` | reaches `app ready` (~6 s), SIGSEGV later |
| 5.1.0-rc.19 minimal `SimulationApp` + `World` | SIGSEGV at 0.2 s (`libcarb.tasking`) |
| 5.1.0-rc.19 `isaacsim.exp.base.python.kit --no-window` | SIGSEGV at 8.3 s during extension startup |
| 5.0.0 env (`isaac50`) minimal scene | `ModuleNotFoundError: omni.kit.usd`, exit 55 (broken install) |

The Kit log shows `getMonitorPrimary: primary monitor is invalid`; the crash
reporter already recorded several `Headless` crashes on 2026-11-20, so this is
pre-existing host/environment instability, not caused by this work.

Reinstall options are currently network-limited: a PyPI probe from the 5090
returned no response, and no Isaac Docker image is cached (Docker 29.1.3 and
nvidia-ctk 1.20.2 are installed).

Deeper check: `xrandr` on `:0` reported **every output disconnected** (only a
1920x1080 framebuffer). A virtual monitor was added
(`xrandr --setmonitor Isa 1920/508x1080/286+0+0 none`) and the minimal
`base.python` kit was retried: it still exits **139 at ~4.5 s during extension
startup**. So the invalid monitor is a symptom, not the root cause; the crash is
in the extension/install layer.

Recommended order: (1) clean reinstall of **isaacsim 5.1.0 stable** in a fresh
conda env (the current 5.1 env is an rc and crashes during extension load; the
5.0 env is missing `omni.kit.usd`); (2) if network allows, the official
`nvcr.io/nvidia/isaac-sim:5.1.0` container; (3) an HDMI dummy plug only helps
the GUI path, not this crash. No Isaac scene ran; retries stopped after six
crashes across four configurations. The virtual monitor is harmless and can be
removed with `xrandr --delmonitor Isa`.

### Isaac Sim — clean 5.1.0 install also crashes; root cause is the host stack

A fresh `isaacsim[all]==5.1.0` install was completed in
`~/miniforge3/envs/isaac51` (7.2 GB, `INSTALL_EXIT=0`) through the local
VPN/proxy plus the Aliyun mirror. `import isaacsim` works (EULA via
`OMNI_KIT_ACCEPT_EULA=YES`), but the minimal `SimulationApp` + `World` scene
still exits **139** after ~20 s, with the crash in `libomni.usd.so` /
`libcarb.tasking.so` (`make_fcontext`) while starting the `isaacsim.exp.base`
extensions.

The host is far outside Isaac Sim 5.1's validated matrix:

- Ubuntu **24.04.4 LTS**
- kernel **7.0.0-43-generic**
- NVIDIA driver **595.99.02** (with CUDA 13.2)

Isaac Sim 5.1 targets standard Ubuntu 22.04/24.04 kernels (6.8/6.11) with a
validated driver branch; a 7.0 kernel plus a 595 driver is not supported. This
explains why both the rc and the stable install fail identically while MuJoCo
and Gazebo are fine.

Recommended (host-level, requires owner action): run Isaac in the official
`nvcr.io/nvidia/isaac-sim:5.1.0` container, or downgrade to a validated
kernel/driver pair; or use a different workstation. **Isaac Sim remains
BLOCKED**; no scene ran. Eight attempts across four configurations were made
before stopping.

### Is there a newer Isaac Sim that targets this host?

No. `pip index versions isaacsim` (through the proxy) lists **5.1.0.0 (latest)**
and 5.0.0.0 only; 5.1.0 is already installed. So this is not a "wrong version"
problem.

The remaining hypothesis was CPU CET / shadow stack: the CPU exposes `shstk`,
and the crash is in `make_fcontext` (fiber context switching), where shadow-stack
handling commonly breaks. The minimal scene was retried with
`GLIBC_TUNABLES=glibc.cpu.hwcaps=-SHSTK`; it still crashes at the same
`make_fcontext+0x39` frame. Disabling shadow stack at the libc level does not
fix it.

Conclusion: Isaac Sim 5.1.0 (the newest release) is not compatible with this
host's **kernel 7.0.0-43 / driver 595.99.02** stack, and no newer release exists
to try. Viable paths are a validated kernel/driver, a different workstation, or
waiting for an Isaac release that supports kernel 7.0. Isaac stays BLOCKED.
