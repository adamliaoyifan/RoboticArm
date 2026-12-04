# 2026-11-11 -- Bound operation native preflight and actual-attachment suffix revalidation

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-REVALIDATE
- depends_on: none
- revision: 4694b206
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 16:30 -- codex/gpt-6

Implement read-only actual native revalidation prerequisite for ST4: original certified six-leg plan only; current full snapshot and actual six-joint state; actual attachment payload and original intended box target; preflight/attached/released stage binding; exact controller-sampled suffix through ValidateRouteV2, no IK/planning/execution. Required current-source and settled-box admission callbacks must explicitly accept; reject stale/model/map/grasp-target/scene-load/knots/deadline/collision failures. Preserve original timed knots and all unrelated obstacles. Named deterministic positives all pass including compatible changed geometry; every negative refuses; real native tests and source/evidence retained. This bounded prerequisite does not close whole execution/orchestrator adoption.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `docs/architecture/production_orchestration.md`

## Open

- Implement read-only actual native revalidation prerequisite for ST4: original certified six-leg plan only; current full snapshot and actual six-joint state; actual attachment payload and original intended box target; preflight/attached/released stage binding; exact controller-sampled suffix through ValidateRouteV2, no IK/planning/execution. Required current-source and settled-box admission callbacks must explicitly accept; reject stale/model/map/grasp-target/scene-load/knots/deadline/collision failures. Preserve original timed knots and all unrelated obstacles. Named deterministic positives all pass including compatible changed geometry; every negative refuses; real native tests and source/evidence retained. This bounded prerequisite does not close whole execution/orchestrator adoption.

## Claim -- eng/codex -- 2026-11-11 16:30 -- codex/gpt-6

- started_at: 2026-11-11T16:30:20+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-11 16:56 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T16:56:06+08:00
- revision: 9c93c8ffbe3cd4241d7d55b47d24164e75d95fed
- tests: 123 passed (42 native plus 81 supporting); native certification regression 10 passed; preparation regression 15 passed; isolated install byte equality passed.
- summary: Read-only actual-geometry native original-suffix revalidation complete; production execution owner adoption remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-REVALIDATE/native_06/summary.json

