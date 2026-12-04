# 2026-11-11 -- Production shared motion ownership

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-OWNER
- depends_on: ST-4-MOTION
- revision: 6db6dbab2e041038f053e8b2046b43857122ebe9
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 18:51 -- codex/gpt-6

Integrate one explicit motion owner in the actual MotionPlannerNode for PlanMotion, PlanMotionV2 and GoToRobotPose, and expose separate session / per-submission lock ownership to the bound operation path. Track every existing MoveGroup, ExecuteTrajectory and FJT transport before dispatch. Handler return, timeout, cancel acknowledgement, unknown acceptance/result and exceptions cannot release the session while motion may remain active; only rejection or terminal action status discharges a tracked transport. A late accepted goal after handler exit must be cancelled and retained until terminal. Block additional sends in a closing/uncertain session, including an old handler attempting fallback after unknown/nonterminal status. Preserve existing successful API/result behavior and bounded diagnostic status; no planner or vacuum changes. Acceptance: every deterministic named concurrency, raw endpoint, late acceptance, cancel, exception, duplicate, nonterminal-status and timeout case has exact expected ownership/output; positive terminal/rejection cases release and permit the next request. Actual ROS action tests exercise production ownership wrappers and real MotionPlannerNode callback bindings with synthetic controllers/native validation, no Gazebo/hardware; AND one pass per behavior, no robot reliability claim. Run focused source-first units, legacy executor/node regressions, isolated install parity and a bounded ROS test profile. Evidence under ST-4-OWNER with source, exact inputs/actions/results/event ownership, manifests/commands/checksums, max128MiB; capture each failed case before fixes, no blind reruns. Full execution/vacuum/observed-OCC adoption remains required in the parent.

## Pointers

- `docs/architecture/production_orchestration.md`

## Open

- Wire and verify actual shared motion ownership across legacy and bound-operation paths.

## Claim -- eng/codex -- 2026-11-11 18:51 -- codex/gpt-6

- started_at: 2026-11-11T18:51:55+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-4-MOTION=1

## Result -- eng/codex -- 2026-11-11 19:19 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T19:19:39+08:00
- revision: a9a334189ff9c3ddcab71d669843f454457885f7
- tests: 8 final actual ROS/native owner cases;46 native/controller regressions;71 offline cases;source/install parity;counterexamples/capture/teardown verified
- summary: Actual motion node shares session/submission ownership across all legacy clients; correlated outer cancellation reaches controller; unknown transport retains ownership. Full operation/vacuum/observed-OCC adoption remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-OWNER/summary.json

