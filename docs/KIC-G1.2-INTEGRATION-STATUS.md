# KIC G1/G1.1 integration status

Task: `TASK-KIC-20260812-G12-G2R1`  
Mode: read-only admission; no merge was performed in G1.2.

## 1. PR state at G1.2 admission

| Repository | G1 | G1.1 | G1.2 dependency |
|---|---|---|---|
| simulation | #24 open, head `e2bbc6b`, base `main`, CI success, blocked by review | #26 **closed/merged into the G1 branch** | G1.2 branch starts at `e2bbc6b` |
| learning | #72 **merged to main** | #73 open, head `98aa55b`, base `main`, CI success, blocked by review | G1.2 stacked on #73 |
| benchmark | #23 **merged to main** | #25 **merged to main** | G1.2 branch starts at main |
| research | #54 open, head `cfc52713`, base `main`, CI success, clean | #56 open, head `8a8bb5a`, base G1 branch, clean | G1.2 branch starts at `8a8bb5a` |
| ops | #65 **merged to main** | #67 **merged to main** | G1.2 branch starts at main |

No self-approval, branch-protection bypass, or unauthorized merge was done.

## 2. Stack relationships

- Simulation G1.1 is **inside** the G1 feature branch (PR #26 merged into it),
  not main. G1 #24 still carries the combined G1+G1.1 change set.
- Learning G1 #72 is merged; G1.1 #73 is rebased onto main.
- Benchmark G1 and G1.1 are merged.
- Research #56 is stacked on G1 #54; neither is merged.
- Ops G1 and G1.1 are merged.

G1.2 PRs must declare the correct base; none should duplicate the G1/G1.1
content or reopen a merged PR.

## 3. Pending review / merge list

1. `jcheng-learning#73` — G1.1, CI success, review/branch protection.
2. `jcheng-research#54` — G1, CI success, review/branch protection.
3. `jcheng-research#56` — G1.1, stacked on #54, review.
4. `jcheng-simulation#28` — G1.2, based on merged main, CI pending.
5. `jcheng-learning#74` — G1.2, stacked on #73, CI pending.
6. `jcheng-benchmark#26` — G1.2, base main, CI pending.
7. `jcheng-research#57` — G1.2, stacked on #56, CI pending.
8. `jcheng-ops#68` — G1.2, base main, CI pending.

## 4. Post-merge regression

| Repository | Main content | Regression | Result |
|---|---|---|---|
| learning | G1 merged | pytest 403 passed / 11 skipped; repo gate OK | PASS (G1 only) |
| benchmark | G1 + G1.1 merged | pytest/gate OK | PASS |
| ops | G1 + G1.1 merged | gate 9 tests OK | PASS |
| simulation | G1+G1.1 merged (`3d328cd`) | pytest 151 passed/2 skipped; gate OK | PASS |
| research | KIC not on main | not applicable | NOT RUN |

The learning G1.1 branch is not merged; its post-merge regression is NOT RUN.
The simulation G1/G1.1 branch is merged and its post-merge regression PASSes.
The research G1/G1.1 content is not merged; its post-merge regression is
NOT RUN.

## 5. Conflicts and parallel activity

- No G1/G1.1 PR was modified by G1.2.
- The simulation G1 branch received later KIC fixes (`fd51826`, `e2bbc6b`) by
  the owner; G1.2 merged them before continuing.
- GSH/DTC/Studio worktrees were not modified.
- No duplicate PR or duplicate evidence source was created.

## 6. Verdict

`G1/G1.1 INTEGRATION STATUS = PARTIAL`  
`POST-MERGE REGRESSION (MERGED REPOS) = PASS`  
`POST-MERGE REGRESSION (OPEN KIC PRs) = NOT RUN`  
`SELF-APPROVAL / BRANCH-PROTECTION BYPASS = NONE`
