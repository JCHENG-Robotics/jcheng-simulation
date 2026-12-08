# GSH C5 seating review

The review branch applies the C5 study changes from `0903704` to Simulation
main `6b2754a`. The C5 runner, its GSH driver and its CRM fixture model
match the files used to generate the original evidence.

## Frozen conditions

- PiPER X in MuJoCo 3.3.7 with the v1.1 rjx mesh overlay and 1 ms physics
  steps. The measured pocket opening is 129 × 87 mm, with 4.89 mm depth.
- `B9_selfcentering_smooth` grasp, a −0.05 mm world-X fixture translation and
  a −0.075 mm world-X reference compensation. The challenge adds a one-time
  +0.010 mm error to the C4 arrival observation used to initialize the
  descent reference.
- XY feedback and world-Y orientation feedback alone form the control.
  The treatment adds a world-X orientation term after the rim-free approach
  settles. It uses the end-of-approach tool orientation, gains of 3 and
  12 per second, and bounds of 0.25 degrees for the integral and 0.30 degrees
  for the correction.
- Both arms recheck the C4 carry. After 500 ms of seat verification, release
  requires active floor contact, depth error within 0.8 mm, and lateral
  error within 0.40 mm of the shifted pocket center. The same checks apply
  after release and retreat.

## Paired results

| Scenarios | Observation bias | Control | Seating world-X feedback | Lowest treated lateral margin |
| --- | ---: | ---: | ---: | ---: |
| Negative grasp X near the failing Y band | 0 mm | 18/24 | 24/24 | 0.01663 mm |
| Negative grasp X near the failing Y band | +0.010 mm | 14/24 | 24/24 | 0.01282 mm |
| Central grasp X | 0 mm | 12/12 | 12/12 | 0.15665 mm |
| Central grasp X | +0.010 mm | 12/12 | 12/12 | 0.15054 mm |
| Positive grasp X | 0 mm | 12/12 | 12/12 | 0.33130 mm |
| Positive grasp X | +0.010 mm | 12/12 | 12/12 | 0.34025 mm |

Margin is 0.40 mm minus the larger of the pre-release and post-retreat
lateral errors. In six central and positive pairs the feedback reduced
margin by at most 0.00450 mm. The evidence covers the sampled conditions
in the existing MuJoCo model. Physical reproduction remains pending.

## Reproduce the complete paired studies

Use Python 3.12 with MuJoCo 3.3.7 and the [GSH asset setup](GSH-GRASP-STABILITY.md).
The original runner reported NumPy 2.5.5. Run from the repository root and
choose a fresh output directory. The two case-grid files are exact copies
of the grids used to freeze the original protocols.

- [Negative-edge grid](../evidence/20261208_gsh_c5_roll_review/negative-edge.json)
- [Central and positive grid](../evidence/20261208_gsh_c5_roll_review/central-and-positive.json)

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
replay_root=/path/to/new/c5-replay
grid_root=evidence/20261208_gsh_c5_roll_review
for study in negative-edge central-and-positive; do
    for bias in zero challenge; do
        observation_bias=0
        if [ "$bias" = challenge ]; then observation_bias=0.010; fi
        for mode in control roll; do
            roll_args=()
            if [ "$mode" = roll ]; then roll_args=(--seat-roll-feedback); fi
            run_dir="$replay_root/$study/${bias}_${mode}"
            protocol_sha256="$(python scripts/gsh_c5.py \
                --case-grid "$grid_root/$study.json" --descent xy_pitch_feedback --trace-pocket \
                --verify-seat-steps 500 --fixture-x-offset-mm -0.05 \
                --pre-insertion-x-offset-mm -0.075 --reference-observation-x-bias-mm "$observation_bias" \
                "${roll_args[@]}" --out "$run_dir")"
            python scripts/gsh_c5.py --out "$run_dir" --protocol-sha256 "$protocol_sha256"
        done
    done
done
```

Each arm records its protocol digest, raw contact and pose traces, case
outcomes and pocket controls. For reproduction on another host, the
absolute mesh path embedded in generated scene XML can change the scene
digest. Preserve the asset version and compare the per-stage measurements
and outcomes.

## Mainline integration replay

The review bundle records the representative replay plan, the full original
case reports and the exact comparison for four cases per study. The replay
includes both observation biases and both controllers for each selected
case, covering previously rescued negative-edge cases and both center and
positive cases. A SHA-256 list covers the bundled files.
