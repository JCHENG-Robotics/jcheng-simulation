# Simulation Process Audit — DTC-20261206-G1

Offline simulation processes only. No device or production process was touched.

## Incidents

1. **Orphan server.** `ros2 launch` exited on SIGINT but the `gz sim` child kept
   running. A later run then shared `/sim/controller_manager` on domain 43,
   showing "controller already loaded" followed by "no controller exists".
2. **Shared partition.** `robot.launch.py` forces `GZ_PARTITION=jcheng-sim`, so
   concurrent or leftover runs are not isolated by partition.
3. **Self-matching cleanup.** A broad `pkill -f <pattern>` matched the
   orchestrating shell's own command line and killed it. The same class of bug
   appeared when an ownership token was set to the worktree path.

## Rules now enforced by `scripts/process_owner.py`

- Requires an explicit ownership token of at least 8 characters.
- Never manages the caller's process group.
- Re-verifies the token in `/proc/<pid>/cmdline` at cleanup time, so a reused
  PID is not killed.
- SIGTERM, bounded wait, then SIGKILL only for recorded PIDs.
- No `killall`, no unscoped `pkill`.

## Evidence

`s scripts/dtc_collision_evidence.py` records ownership before shutdown and
cleans up after. The recorded run reported `PASS_COLLISION_CLOSURE` and left
`0` Gazebo processes.

## Residual risk

The launch still hard-codes `GZ_PARTITION`. Making it unique per experiment is a
recommended follow-up; until then, run one plant at a time on domain 43.
