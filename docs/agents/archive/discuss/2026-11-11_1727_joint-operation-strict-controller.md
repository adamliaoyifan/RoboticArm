# 2026-11-11 -- Complete-operation original timed path controller transport

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-MOTION
- depends_on: ST-4-REVALIDATE,ST-4-ISSUANCE
- revision: 52a6b6d55db5507df94048e9e7bfea7765f25485
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 17:27 -- codex/gpt-6

Implement the actual MoveIt ExecuteTrajectory transport for one original complete-operation leg, with no knot/time/J6/winding edits and no planner. The complete-operation owner must provide its shared motion arbiter, actual native suffix validation, current source authorization and fresh measured six-joint state. Only fully bound positive native admission and a second current-source/start check can send a goal. Only matching controller SUCCEEDED plus MoveIt SUCCESS and measured final q can succeed. Rejection/abort/error/refusal gives no next action. Pending or late acceptance, cancel, timeout and transport uncertainty retain ownership until a real terminal receipt; late acceptance must be cancelled, and a second submission must refuse while unresolved. No vacuum/scene/map capability. The frozen observation ruling is recorded: actual contact revalidation uses this box's frozen pre-grasp observation and measured attachment; no substitution of new camera frames.

Acceptance: every named deterministic real ROS/native/controller-fixture positive passes, every admission/source/full-turn start/endpoint/controller refusal fails; captured controller goal knots/time/derivatives equal original plan exactly, global planner calls zero; late acceptance is cancelled and unresolved submission count never exceeds one. One execution per case, aggregate AND tests behavior rather than robot reliability. Actual hardware and production owner adoption are separate, not certified here.

Dump matrix: original bound plan/current full scene/actual geometry and native CDR at admission; actual ExecuteTrajectory goal, acceptance UUID and terminal CDR at transport; synthetic measured joint samples, case mode and outcome at endpoint. Freeze source/model/native executable and logs. Exact failed case window, total <=256MiB; retain failures separately before repair. Capture-health requires replayable original inputs, joined IDs, checksums and clean executor/backend teardown. Dedicated ROS domain 174 fixture; no Gazebo/controller hardware. Expected capture overhead is diagnostic, not latency evidence.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`

## Open

- Implement strict original-timed-operation controller submission and cancellation/terminal ownership; actual native + ROS action behavioral gate, no planner or winding changes.

## Claim -- eng/codex -- 2026-11-11 17:31 -- codex/gpt-6

- started_at: 2026-11-11T17:31:49+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-4-REVALIDATE=1,ST-4-ISSUANCE=1

## Result -- eng/codex -- 2026-11-11 17:42 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T17:42:57+08:00
- revision: 760074591c71094208d8e589cee1987757548ee7
- tests: 46 native/action cases + 91 related regression tests pass; installed module hash matches; capture health and teardown pass
- summary: Strict original timed leg transport with native/source/fresh raw-joint admission, exact goals and terminal ownership; actual ROS action fixture. Whole ST-4 production adoption remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-MOTION/native_04/summary.json

