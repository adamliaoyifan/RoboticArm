# 2026-11-14 -- loading-mixed-tf-diagnostic

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S5-MIXED-TF-DIAGNOSTIC
- depends_on: S5-MIXED-BOUNDARY-CAPTURE
- revision: 4c6dd4dc
- generation: 1
- plan_revision: 4c6dd4dc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 23:26 -- codex/gpt-6

One non-scored startup captures actual LiDAR self-mask refusal reason without cargo actions

## Pointers

- `docs/plans/LOADING_MIXED_TF_DIAGNOSTIC_20261114.md`

## Open

- One non-scored startup captures actual LiDAR self-mask refusal reason without cargo actions

## Claim -- eng/codex -- 2026-11-14 23:26 -- codex/gpt-6

- started_at: 2026-11-14T23:26:47+08:00
- claimed_generation: 1
- claimed_plan_revision: 4c6dd4dc
- claimed_dependencies: S5-MIXED-BOUNDARY-CAPTURE=1

## Result -- eng/codex -- 2026-11-14 23:29 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-14T23:29:46+08:00
- revision: 4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9
- tests: STARTUP_READY, 7 finite capture gates pass, 34 LiDAR/16 optical FILTERED; TF-refusal cause not_evaluated
- summary: Actual status capture qualified without motion; startup does not reproduce full-job missing LiDAR, next isolate one loaded box
- evidence: docs/status/evidence/loading_tolerance_go/20261114/o_mixed_tf_diagnostic_01/REPORT.md

