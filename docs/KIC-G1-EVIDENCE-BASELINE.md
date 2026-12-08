# KIC G1 evidence baseline

Task: `TASK-KIC-20261208-G1.1-G2R`  
Predecessor: `TASK-KIC-20261208-G1`  
Status: read-only baseline, 2026-12-08. No G1 evidence was modified.

## 1. G1 pull requests at admission

| PR | Head SHA | State | CI | Review / merge |
|---|---|---|---|---|
| `jcheng-simulation#24` | `ccb04fa` | open | success | no approval; branch protection blocks |
| `jcheng-learning#72` | `92755d7` | open | success | no approval; branch protection blocks |
| `jcheng-benchmark#23` | `49a3a93` | open | success | no approval; branch protection blocks |
| `jcheng-research#54` | `600a664` | open | success | no approval; branch protection blocks |
| `jcheng-ops#65` | `2907083` | **merged** | success | merge commit `572d6b5` on main |

No G1 PR was self-approved. The G1.1 branches are stacked on the four open G1
heads; the ops G1.1 branch is based on merged main. This preserves the G1
evidence without rewriting the open PRs.

## 2. G1 artifacts and hashes

| Artifact | SHA-256 |
|---|---|
| `KIC-20261208-G1-REPORT.md` | `fbc9d76a436385e3abf88866b0941b535bb23eec486494374b62852d29789297` |
| `docs/KIC-ACCEPTANCE-PROTOCOL.md` | `45216ea8287fd0b7287c1265fab790552e5be1188b36a9057f5ea9802ccaf120` |
| `docs/KIC-TO-GSH-HANDOFF.md` | `2a0d6ddad4153caa17b60345b4b42addedd8de2d0a988ad768a054fe7f6e38fd` |
| `docs/KIC-TO-OCM-HANDOFF.md` | `8f03f3bac24e216d46c775a422139a7327c37658642baf0d3bb5b956c231d524` |
| simulation `evidence/20261208_kic/SHA256SUMS` | `c925e15a114e7c1ff599c5a6f9ce151afaf93558b33b2acd7dcaac07ed60a016` |
| learning `evidence/20261208_kic/SHA256SUMS` | `1ada14d83469287781a1a73c7ca27b4a6105cc4e6da7c528b0a9d47e4a709c09` |
| learning `reference_frame_match.json` | `db50871d65b0b4cd70affe783018b9e7c1ef028f0c405a93e0f14ee687e16d21` |
| benchmark engine report | `099c2c5abed0112317487674fb0463fc54ace0564f4c1f8e20bffc6ae98d3051` |
| benchmark historical report | `03297e0aa301e90bdc71803573b7854fd1ed051998385b2ee0c63a016f727f11` |
| research result | `3a40978e14523119d1a47a63a7957deff2dffe8b0f1045a1aa1497ca4babf527` |
| ops debt note | `d7e64cea8fd9cb3b4bc6d22cc35d4499026249856a57aab554a1142fee522c60` |
| DTC-CRM report | `680e279507caa9abe0203ebdb4216e13809281d930ab46195adceb84d8b74fe0` |
| DTC dataset identification | `27025e3a3ed4c5ae80e913e6e41783b638c9536901169700148f021f63603ac8` |

## 3. Raw/native data

| Dataset | Fingerprint | Role |
|---|---|---|
| `piper_20261129_085556_train` | `sha256:b654ae5498fb28db99dac02cf4a6bbb1925d2ff47679921e1ad9d21dcb80651e` | reference raw |
| `1127-20` | `sha256:9d28574ba57ea12c5abe6709c73914288460e4e6bcf9580cccff7b29bf33bdee` | target raw |
| `own-real-piper_x-20261129-000004` | native `SHA256SUMS` root hash (G1 manifest) | canonical native |

The fingerprints cover data and metadata; media is excluded and that boundary is
recorded in the audit manifests.

## 4. Recorder and model sources

| Source | SHA-256 |
|---|---|
| `own_real.py` recorder conversion | `89c782213ee777ebd8e107753fefbeba0947656052372574be867d3454125504` |
| `piper_semantics.py` mapping | `cd8be69de590515b5efb5441e75a8dcc2bafa18b312642ed36f0cfea7bbbd56d` |
| `piper_x_description.urdf` | `93eb2a84d01df81566a3c1ed275626d93a1c4275564a30c7899a35a672e265bb` |
| `piper_x_with_gripper_description.xacro` | `88561fe45a3f4e639c7a233b13574d88d7707b545110cb30b983e360cdb57420` |
| MJCF `piper_x_gripper.xml` | `650ac00eab4de4cae68151b2b59a9501b3f7b4fbe480e7f48e97addbd3cfdbfc` |
| `physical_parameters.yaml` | `6ed1e0b61dc5ea4ce009474bc201d86ec44811c271b633f760b6d379c4a3ba37` |

## 5. Admission conclusions

- G1 raw evidence is present and untouched.
- G1 closed the K1 reconstruction under an inferred 1127-20 mapping.
- G1 did **not** establish physical joint signs, zero offsets, TCP, gripper gap
  or K2/K3.
- G1's 94-state residual is re-opened in G1.1 as a data-lineage question, not
  assumed to be floating-point error.
- Ops debt note is merged; the audit-fed registry still requires a reviewed
  import.
