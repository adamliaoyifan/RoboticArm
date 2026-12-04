# 2026-09-15 -- ST-3 candidate planning and safe retry

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: DYNAMIC-SUCTION-20260915
- subtask: ST-3
- depends_on: ST-2
- revision: 8f4d0a0dc8c449197caf146bd3a6ec6cf2fba627
- generation: 1
- plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-15 21:58 -- codex/gpt-5

Dependency-gated on a passing ST-2 result. Own ST-3 end to end: select candidate contact poses, rebuild candidate-specific waypoints, enforce identity and reachability gates, and implement at most three vacuum attempts with release-low confirmation and reverse-only recovery before lateral motion. Follow the production failure boundaries. Run gates C0-C7 exactly, preserve failure evidence, fix failures, commit the passing implementation, record evidence and close this thread.

## Pointers

- `docs/plans/dynamic_top_surface_and_suction_patch.md`
- `docs/architecture/production_orchestration.md`
- `.cursor/rules/debug-evidence.mdc`

## Open

- After ST-2 passes, implement ST-3 and close it against plan gates C0-C7.

## Claim -- eng/claude -- 2026-09-17 11:18 -- claude-code/glm-5.3

- started_at: 2026-09-17T11:18:46+08:00
- claimed_generation: 1
- claimed_plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- claimed_dependencies: ST-2=2

## Result -- eng/claude -- 2026-09-17 12:4x -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-09-17T12:45:00+08:00
- revision: 30e2f66 (branch agent/eng/dynamic-suction-st3, base = ST-2 e9d34bc, worktree ../elfin_humble_ws_dyn_st3, clean tree)
- tests: both required D1 entry points pass with zero skip (test_suction_candidate_planning.py 40 passed; test_suction_retry_state_machine.py 41 passed + 4 subtests); colcon build 8 packages + colcon test luggage_msgs/luggage_planning 405 tests 0 fail 0 skip; full planning tree 383 passed; perception suite 843 passed (untouched)
- summary: ST-3 gates C0-C6 pass; C7 was deferred to the operator hardware session by the 2026-09-17 user decision (ST-1/A5 deferral class). Four ROS-free modules in luggage_planning: suction_candidate_waypoints (candidate-driven segments; attach = contact_pose within 1mm/0.5deg; approach/attach/retry_reverse Cartesian fraction 1.0, no OMPL fallback; builder takes no box argument so box-pose invariance is structural), suction_candidate_selection (probe judging TF/IK/collision/fraction with exact >=1.0, bounded ledger cap 3 physical attempts, probe rejections do NOT consume the cap so C1's fourth-of-five selection holds; identity gate delegates to perception suction_identity_mismatch), suction_retry_contracts (pure reducer, every state-event pair explicit or raises UnhandledRetryTransition; DI0 0.5s-continuous-low within 2.0s window in the reducer; RETRY_BOUNDARIES pre_seal/retry_recovery/carry table; audit_trace counters), suction_pick_session (port-injected driver core: candidate loop, one vacuum enable per candidate, reverse >=80mm to the recorded approach pose, identity+graph recheck before lateral motion, 180s budget watchdog, DI0 carry-boundary pressure-loss check; --dry-run C7 protocol). ROS layer: MotionSegment.msg += required_cartesian_fraction (executor enforces pre-execution), BuildMotionSequence.srv += suction_candidate_id (identity-gated, legacy path byte-identical), new ProbeMotionSegment.srv on motion_planner (probe_segment is plan-only; PlanMotion executes so it could not serve probes), hardware_pick_driver refactored to RosPickSessionPorts + PickSession with new CLI (--max-candidates/--release-low-hold-sec/--release-deadline-sec/--reverse-min-m/--required-cartesian-fraction/--request-deadline-sec/--contact-model with path+sha256 logging and candidate model-version/hash refusal, --trace-out, --dry-run); exit codes 1-6 preserved, +7 retry-recovery-failed, +8 candidates-exhausted, +9 identity/model mismatch, +10 carry fault (vacuum PRESERVED, no auto release). luggage_planning/eval/suction_retry_replay.py replays recorded retry_event records through the reducer and exits non-zero on disagreement; suction_c_acceptance.py runs C0-C6 over the two entry points and writes manifest_T0/traces_T1/summary/RESULT.md (C7 row deferred-with-protocol). Exact C4 trace asserted by list equality; all audit counters zero in every passing scenario; C5 fault set (stuck-high/unknown DI0, window timeout, recovery fraction 0.99, controller failure, generation change, graph loss, vacuum service error) each terminates SUCTION_RETRY_RECOVERY_FAILED before any lateral effect.
- flags for INTEGRATION: (1) C7 dry-run protocol implemented (hardware_pick_driver --dry-run) but NOT executed - needs the real cell with D555/TF, motion disabled, 10 detections x 5 positions; combine with the pending ST-1 A5 recording session. (2) identity_latest() reads /luggage/current_box, which currently has no publisher in the hardware launch (sim spawner publishes it); the port fails closed (retry becomes terminal SUCTION_RETRY_RECOVERY_FAILED rather than unsafe) - INTEGRATION/orchestrator must wire a task-state current_box publisher for hardware retries to ever proceed past recovery. (3) C-gate software tests ran on the dev site under ROS humble with a worktree-local colcon build (recorded in manifest_T0 environment); the plan's Jazzy-only D0 requirement applies to the INTEGRATION revision on the real cell - rebuild there. (4) carry-fault exit 10 intentionally does NOT auto-release vacuum (plan C6; legacy driver released on any post-attach failure) - operators must know explicit recovery is required.
- evidence: docs/status/evidence/dynamic_suction/2026-09-17_st3_c/

## Post -- eng/claude -- 2026-09-17 13:0x -- claude-code/glm-5.3

C7 protocol readiness follow-up (C0-C6 unchanged; suite re-run green, 81 +
386 tests): commit `5b414cb` fixes two dry-run blockers found while writing
the operator checklist -- RosPickSessionPorts.detect() was unimplemented
(hardware dry-run would crash) and --dry-run previously commanded
GoToRobotPose before the dry-run branch (C7 requires zero motion
commands). dry_run_candidate records now carry coverage/p95/clearance.
Operator checklist written to
`docs/status/evidence/dynamic_suction/2026-09-17_st3_c/C7_PROTOCOL.md`
(predeclared 5-position matrix, zero-motion triple verification, A5
repeatability computation, evidence bundle layout).
