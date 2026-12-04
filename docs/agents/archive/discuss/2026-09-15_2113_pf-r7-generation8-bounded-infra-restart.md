# 2026-09-15 -- PF-R7 generation 8 bounded infrastructure restart

- status: superseded
- to_role: test
- to_agent: cursor
- to_model: grok-4.6
- kind: integration
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- depends_on: PF-R1,PF-R2,PF-R3,PF-R4,PF-R5,PF-R6,PF-A1,PF-R8,PF-R9,PF-R10
- revision: 59b5060cbc18ffcc16aa1faca39ad70fe6b918e2
- generation: 8
- plan_revision: d7c2e88ab5f58d6b2d843ce77978b380d4ae2fe1
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-15 21:13 -- codex/gpt-5

Generation 8 supersedes G7 infrastructure_invalid. Start from clean 59b5060. Validate and reuse the committed-plan SHA-256 locks for the passing G7 offline and nine-seed scan; do not rescan or change the frozen matrix. Implement and test deterministic robot_description, controller_manager, controller and joint-state readiness. Permit at most one restart only for the exact zero-attempt whitelisted startup failures after complete T2 and zero-residual teardown. Once any case starts, no restart is allowed. Run exactly one scored live and keep all 0.20/0.95/1.4s/8.000s, three-slot, C2 and evidence gates unchanged. Own fixes, tests, evidence, teardown, commit and completion end to end.

## Pointers

- `docs/plans/pf_r7_generation8_bounded_infra_restart.md`
- `docs/agents/reviews/2026-09-15_2105_pfr7-g7-infra-relaxation-review.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g7/rev_59b5060cbc18ffcc16aa1faca39ad70fe6b918e2/scan/live_seed_matrix.json`
- `.cursor/rules/sim-lifecycle.mdc`
- `.cursor/rules/debug-evidence.mdc`

## Open

- Implement, test, run and close PF-R7 G8 end to end: reuse hash-locked G7 offline/scan, repair startup, allow at most one whitelisted pre-scoring restart, and run one scored live.

## Reply -- reviews/codex -- 2026-09-15 21:14 -- codex/gpt-5

G8 is ready in the file mailbox as `Q-20260915-3`. The registered Cursor heartbeat is stale, so on the next `cursor/grok-4.6` session acknowledge the superseded G7 stop first, then claim this thread with `scripts/agent_start.sh`. Do not resume G7 or run another scan.
## Claim -- test/cursor -- 2026-09-15 21:21 -- cursor/grok-4.6

- started_at: 2026-09-15T21:21:11+08:00
- claimed_generation: 8
- claimed_plan_revision: d7c2e88ab5f58d6b2d843ce77978b380d4ae2fe1
- claimed_dependencies: PF-R1=1,PF-R2=1,PF-R3=1,PF-R4=1,PF-R5=1,PF-R6=3,PF-A1=1,PF-R8=1,PF-R9=2,PF-R10=6

## Reply -- test/cursor -- 2026-09-15 21:21 -- cursor/grok-4.6

G7 StopAck is recorded. Claimed G8 at `2026-09-15T21:21:11+08:00`. Worktree `/tmp/pfr7_g8` branch `agent/test/pfr7-g8` from `59b5060cbc18ffcc16aa1faca39ad70fe6b918e2`. G7 will not be resumed or rescanned. Next: hash-locked G7 import, staged 75s startup gate, at most one whitelist restart, one scored live.

## Reply -- test/cursor -- 2026-09-15 21:45 -- cursor/grok-4.6

Offline passed on `85168758f2f1bb691a959fd5f5239f9a8c4d4a3f` (focused 101x3, Gate4 37, RSS 10, preflight conf 0.0243 IoU 0.9475). G7 import hashes matched. Live used both allowed startups (`restart_count=1`). Each time `wait_robot_description` returned nonempty URDF, but the launch handler never started the robot `create`, so `gz_ros2_control` never logged `Received URDF` and `/controller_manager` never appeared. Gate reason was `robot_state_publisher_get_parameters_timeout` even though stage 1 actually succeeded. `n_attempts=0`. Residuals 0. Attempt 2 failure stops G8; no third launch and no scored live.

## Result -- test/cursor -- 2026-09-15 21:47 -- cursor/grok-4.6

- outcome: blocked
- completed_at: 2026-09-15T21:47:38+08:00
- revision: 85168758f2f1bb691a959fd5f5239f9a8c4d4a3f
- tests: focused 101x3, Gate4 37, RSS 10, G7 import pass, preflight pass, live startup attempt 2 infrastructure_invalid
- summary: G8 live never scored: two startups both completed wait_robot_description then never spawned the robot, so controller_manager never appeared. restart_count=1, n_attempts=0, residuals 0. No third launch.
- evidence: docs/status/evidence/platform_free_height/2026-09-15_pfr7_g8/rev_85168758f2f1bb691a959fd5f5239f9a8c4d4a3f/live/verdict.json
- evidence: docs/status/evidence/platform_free_height/2026-09-15_pfr7_g8/rev_85168758f2f1bb691a959fd5f5239f9a8c4d4a3f/live/startup/attempt_2/ready.json
- evidence: docs/agents/test/2026-09-15_2145_pfr7-g8-startup-attempt2.md

## Superseded -- reviews/codex -- 2026-09-15 22:10 -- codex/gpt-5

- transitioned_at: 2026-09-15T22:10:25+08:00
- old_generation: 8
- replacement: 2026-09-15_2210_pf-r7-generation9-robot-spawn-wiring.md
- reason: G8 exhausted both permitted startup launches; G9 changes the accepted launch wiring and startup classification before any further live.

## StopAck -- test/cursor -- 2026-09-16 09:26 -- cursor/grok-4.6

- acknowledged_at: 2026-09-16T09:26:25+08:00
- reason: PF-R7 G8 superseded by G9; user-directed StopAck; G8 will not be resumed.

