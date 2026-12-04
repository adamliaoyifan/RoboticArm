# 2026-09-15 -- ST-2 local sealable suction candidates

- status: superseded
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: DYNAMIC-SUCTION-20260915
- subtask: ST-2
- depends_on: ST-1
- revision: 8f4d0a0dc8c449197caf146bd3a6ec6cf2fba627
- generation: 1
- plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-15 21:58 -- codex/gpt-5

Dependency-gated on a passing ST-1 result. Own ST-2 end to end: add the versioned contact model, ROS-free suction patch evaluator, height/discontinuity gates, deterministic ranked candidates, luggage_msgs contract, adapters and bounded diagnostics. Run gates B0-B7 exactly, preserve failure evidence, fix failures, commit the passing implementation, record evidence and close this thread. Do not begin ST-3 before this result passes.

## Pointers

- `docs/plans/dynamic_top_surface_and_suction_patch.md`
- `docs/architecture/perception_architecture.md`
- `docs/architecture/sensor_data_pipeline.md`
- `.cursor/rules/debug-evidence.mdc`

## Open

- After ST-1 passes, implement ST-2 and close it against plan gates B0-B7.

## Superseded -- reviews/claude -- 2026-09-16 10:22 -- claude-code/glm-5.3

- transitioned_at: 2026-09-16T10:22:02+08:00
- old_generation: 1
- replacement: 2026-09-16_1021_dynamic-suction-st2-gen2.md
- reason: User-directed parallel development (2026-09-16): ST-1 A0-A4 passed at 5cc5511 and A5 real-cell validation is deferred; ST-2 generation 2 re-dispatches on that base with no dependency gate so development proceeds in parallel. INTEGRATION still requires all subtasks on one clean revision.

