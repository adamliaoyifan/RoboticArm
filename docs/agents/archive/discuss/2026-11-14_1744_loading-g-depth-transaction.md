# 2026-11-14 -- loading-g-depth-transaction

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-DEPTH-TRANSACTION
- depends_on: S3-O-REGRESSION
- revision: 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0
- generation: 1
- plan_revision: 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 17:44 -- codex/gpt-6

Route existing full-depth ray fusion through sole G store transaction; preserve fusion and native resolution, qualify identity/retry/snapshot/legacy behaviour.

## Pointers

- `docs/plans/LOADING_G_DEPTH_TRANSACTION_20261114.md`

## Open

- Route existing full-depth ray fusion through sole G store transaction; preserve fusion and native resolution, qualify identity/retry/snapshot/legacy behaviour.

## Claim -- eng/codex -- 2026-11-14 17:44 -- codex/gpt-6

- started_at: 2026-11-14T17:44:34+08:00
- claimed_generation: 1
- claimed_plan_revision: 7106e0d13a741af578bbe4fdf3bd5c010a58c5f0
- claimed_dependencies: S3-O-REGRESSION=4

## Result -- eng/codex -- 2026-11-14 17:50 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-14T17:50:20+08:00
- revision: 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349
- tests: 83 tests and 22 subtests pass; 1/2/5cm exact existing-kernel equivalence, no-mutation rejections, sensor-scoped retry, lifecycle/source and legacy regression
- summary: Existing full-depth fusion now has G transactional ownership. No fusion or sensor behaviour tuning; ROS ingress, initialization and G physical closure remain pending.
- evidence: docs/status/evidence/loading_tolerance_go/20261114/g_depth_transaction/qualification.json

