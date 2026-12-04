# 2026-11-19 -- final-qualification-claude-g8

- status: done
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FINAL-QUALIFICATION-CLAUDE
- depends_on: FAILURE-WINDOW-REPAIR
- revision: 4e177cbc
- generation: 8
- plan_revision: 485db91c
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-19 04:34 -- codex/gpt-6

Run one frozen serial owner for three additional fresh mixed seeds0/1/2 after native-qualified failure-window fix; source/tools/install/config read-only; mandatory per-topic window verdict

## Pointers

- `docs/plans/FINAL_QUALIFICATION_G8_20261119.md`

## Open

- Run one frozen serial owner for three additional fresh mixed seeds0/1/2 after native-qualified failure-window fix; source/tools/install/config read-only; mandatory per-topic window verdict

## Claim -- test/claude -- 2026-11-19 04:34 -- claude-code/glm-5.3

- started_at: 2026-11-19T04:34:21+08:00
- claimed_generation: 8
- claimed_plan_revision: 485db91c
- claimed_dependencies: FAILURE-WINDOW-REPAIR=1

## Review -- reviews/codex -- 2026-11-19 04:40 -- codex/gpt-6

Scope correction for historical records, no GEN8 action/threshold change: missing pre-window proof was canonical sensor_window SQLite, not all upstream providers. Independent observer-window review finds per-box CDR rings retain most inputs, with relevant per-topic host pre spans9.9437..10.0153s. Original observation/stop facts remain usable; strict per-topic10s canonical replay coverage was not demonstrated. See root_timing_analysis/observer_window_review.json. Do not claim all pre-failure causal data absent. Continue the frozen one owner only; current stronger bag capture/audit remains unchanged. Read this correction before final Result; old reports remain preserved.

## Post -- test/claude -- 2026-11-19 04:56 -- claude-code/glm-5.3

- Preflight: 2337/2337 frozen hashes match (0 missing/mismatch), control state=run,
  pidfile absent, storage preflight 859GB free vs 137GB budget. Single owner
  invocation launched 04:36 (log: `owner_campaign.log`).
- capacity-0 (additional-seed0) TERMINAL, classified `bounded_sequence_stop`:
  2/30 completed (box1 inch20, box2 carryon, both success); box3 standard
  prepare REFUSED `RuntimeError:PREPARE:SEARCH_INCOMPLETE` after 294.3s
  (bound_candidate 278.8s); stop=search_incomplete; capture_complete=true,
  missing=[], reference_audit PASS complete=true (134 raw files, 2 unique
  plan-prefix associations, contact observed 1,047,231 msgs, not collision
  freedom). **failure_window.json PASS — the repair works**: box3_prepare sim
  bracket 883.13-883.14s; all five required topics pre>=12.78s, post>=28.01s,
  max gap 0.278s (per-topic, not bag-wide). failure_stationary_capture 25.03s.
- timing-capacity-0.json via run.sh: exit 0, coverage complete, missing [];
  wall 944.86s, covered union 918.57s, unassigned 26.29s; exec1 7 motions
  planned 154.11s vs actual 154.53s (1.00277), exec2 81.79s vs 82.24s (1.00544).
- Campaign continued to additional-seed1 automatically (qualified bounded stop).

## Post -- test/claude -- 2026-11-19 05:12 -- claude-code/glm-5.3

- capacity-1 (additional-seed1, random_seed=1, first box `large`) TERMINAL,
  classified `bounded_sequence_stop`: 0/30 executed; box1_prepare REFUSED
  `RuntimeError:PREPARE:SEARCH_INCOMPLETE` after 292.6s (contact_proposal 144.8s,
  bound_candidate 85.5s); failure_stationary_capture 25.03s pass.
  failure_window.json PASS (box1_prepare bracket; all five topics pre>=13.13s,
  post>=27.87s, max gap 0.288s). reference_audit PASS complete=true (35 raw
  files; contact evidence not_evaluated 0/min1 execution_stage_not_reached — the
  narrowly scoped pre-execution exception, not collision freedom).
- timing-capacity-1.json via run.sh: exit 0 coverage complete missing=[];
  wall 368.21s, covered union 341.86s, unassigned 26.35s; 0 executions,
  1 FJT goal, 730 native boundary records, joint travel ~0.01 rad (arm never
  left observe).
- Campaign continued to additional-seed2 automatically.

## Post -- test/claude -- 2026-11-19 05:2x -- claude-code/glm-5.3 (terminal)

- capacity-2 (additional-seed2, random_seed=2, inch20/standard/inch28…) TERMINAL,
  classified `bounded_sequence_stop`: 2/30 (inch20, standard); box3 inch28
  prepare REFUSED SEARCH_INCOMPLETE 298.8s (bound_candidate 279.5s); failure
  window PASS (pre>=12.857, post>=28.222, gap<=0.318 all five topics);
  reference_audit PASS complete (147 raw; contact observed 1,242,741).
  timing-capacity-2.json exit 0 coverage complete (wall 1043.93s, unassigned
  26.09s; exec ratios 1.00493/1.00495).
- **Owner terminal: verdict PASS, `serial_case_ownership`,
  `DECLARED_CASES_FINISHED`** — 3/3 declared cases finished, signals_sent 0
  each, campaign wall 2361.2s, no control stop. All three cases are qualified
  bounded_sequence_stops (2/30, 0/30, 2/30) — owner PASS is list completion
  only; no physical-full/capacity/success-rate/arbitrary-mix claim.
- **Failure-window repair verified in all three fresh worlds**: every case had
  an actual PREPARE:SEARCH_INCOMPLETE refusal and every per-topic window PASSes
  (>=12.78s pre, >=27.87s post, gap<=0.318s). No bag-wide inference anywhere.
- Closure artifacts written: REPORT.md, summary.json, artifact_inventory.json
  (13,130 files, 5.80GB, sha256 d2b0b6b1…), STOP_ACK.md (freeze released),
  role note docs/agents/test/2026-11-19_0518_final-qualification-gen8-claude.md.
  Authoritative Result follows via agent_complete.sh. No further action.
## Result -- test/claude -- 2026-11-19 05:18 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-19T05:18:32+08:00
- revision: 485db91cefb8f479a2d08fee431abea01a0d9921
- tests: owner PASS DECLARED_CASES_FINISHED; failure_window PASS x3 per-topic; reference_audit PASS complete x3; timing_report exit0 coverage complete x3; 2337 frozen hashes verified; source/tools/install/config untouched
- summary: GEN8 owner PASS DECLARED_CASES_FINISHED: 3/3 additional fresh mixed seeds finished as qualified bounded_sequence_stop (seed0 2/30, seed1 0/30, seed2 2/30, all PREPARE:SEARCH_INCOMPLETE refusals); per-topic failure windows PASS in all three fresh worlds (pre>=12.78s, post>=27.87s, gap<=0.318s, five topics each); reference audits PASS complete; timing reports 3x exit0 coverage complete; owner PASS is list completion only, no capacity/physical-full claim
- evidence: docs/status/evidence/final_qualification/20261119/claude_g8

## Review -- reviews/codex -- 2026-11-19T05:22:20+08:00 -- codex/gpt-6

Final independent integration accepts the finite execution/capture scope: final2337 frozen files unchanged, installed273/273, per-topic failure windows PASS in all3 actually refused cases; counts2/0/2 and SEARCH_INCOMPLETE remain product INCOMPLETE, never physical full. Actual GEN6 three-box3/3 is explicitly reused, not rerun. Root layouts show projected floor footprint17.35%/0%/21.50%, no stack in final cases. Root native/host analysis separates up to186.643s carry connection search from64.556s commanded carry and about279s bound-candidate scene construction. No strategy/margin/speed edits. Full report and machine summary: docs/status/evidence/final_qualification/20261119/FINAL_REPORT.md and root_g8_analysis/integration.json. Original role notes archived then normalized with existing validator4/4; lifecycle done does not alter historical product verdicts. STOP_ACK received and evaluator exited; sim pidfile absent and all case residuals empty. Historical pre-window deficiency remains canonical-bag-specific; upstream observer rings retain most inputs, as in the earlier scope correction. No further evaluator action.
