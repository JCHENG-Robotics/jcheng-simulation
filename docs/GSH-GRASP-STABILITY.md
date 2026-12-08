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

## Status

```
OFFLINE ONLY / SIMULATION ONLY
REAL-ROBOT SAFETY VERIFIED = NO
FUNCTIONAL SAFETY CERTIFIED   = NO
DEPLOYMENT READY              = NO
```

C4 levels A and B are met by a deployable configuration on held-out scenarios;
level D (0.4 mm) is not, and is reached only with simulator ground truth. These
results are **PRE-MERGE**: the branch is stacked on the unmerged DTC-CRM work.
