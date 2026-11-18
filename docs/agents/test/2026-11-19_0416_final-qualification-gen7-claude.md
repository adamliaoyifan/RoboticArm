# 2026-11-19 -- final-qualification-gen7-claude

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FINAL-QUALIFICATION-CLAUDE
- generation: 7
- plan_revision: e43dba6b
- revision: e43dba6b
- base_revision: 81b38e9a
- started_at: 2026-11-19T04:08:26+08:00
- completed_at: 2026-11-19T04:16:30+08:00
- thread: docs/agents/discuss/2026-11-19_0406_final-qualification-claude-g7.md

## Summary

Finite sequence completed; raw product/capture flags and later root T2 adjudication remain distinct. See Result summary and Reviews ruling below.

## What ran

Read-only GEN7 scoped qualification: pre-launch slot/pidfile check (free), 2,335
frozen campaign files re-hashed (0 missing/0 mismatch) against
evidence_repair/install identities, control `state: run`; then exactly one
invocation of the frozen serial owner `scripts/production/qualification_campaign.py`
(background, durable own log). No simulation/rehearsal sibling, no rebuild, no
639-test rerun, no source/tool/config/test/install/threshold edits, no process
signaling.

## Result summary

Owner PASS = declared finite case list finished (serial_case_ownership,
DECLARED_CASES_FINISHED) — not physical full, not capacity, not global migration
(frame-27 open). The one additional seed2 case (lineage: explicitly additional
after GEN6 seed2 engineering_preempted; no splice): 364.55 s ≤ 27600 s bound,
**1 of 30 boxes completed (inch20, plan e2302828…), box 2 (standard) not executed —
bounded_sequence_stop / observation_insufficient
(COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE)** with capture_complete=true,
missing=[], residuals_after=[], reference audit complete PASS (contacts observed
143,900 ≥ min 1; proves_collision_freedom=false), two complete failure rings
(≥10 s pre / ≥5 s post, 0 drops), full 334 s sensor window. Qualifying finite
sequence stop, not product capacity success; no success rate claimed; floor
utilization/support/gaps and physical layout left to root's separate analysis.
Frozen timing_report exit 0 coverage complete (prep 31.695 s; carry_connection
8.740 s; 7 motions planned 94.074 s vs actual host 94.481 s, ratio 1.00433;
unassigned wall 24.798 s).

Scoped reuse: GEN6 CP0/1/3/4/5/6 identities; CP2 639+153 subtests 0 fail
(engineering 67ebb75f, not rerun); rehearsal identity-reused (new 0); three-box
3/3; seed0 as-is; seed1 separately named reference rejudgment (35 raw files,
contacts not_evaluated 0/min 1 before execution — never collision freedom).

Signal-timeline correction preserved: first evaluator signal 03:30:37, root
enforcing stop 03:30:45; unsupported 03:30:24 not reproduced.

## Verification

- `jq`/python re-hash of `campaign.json` frozen_files: 2335/2335, mismatch 0.
- Owner single invocation: `owner_result.json` verdict PASS; signals_sent 0.
- `scripts/production/run.sh python3 scripts/production/timing_report.py --run
  <A>/capacity-2 --output <A>/timing-capacity-2.json` → exit 0,
  `{"coverage": "complete", "missing": []}`.
- Case acceptance: manifest capture_complete=true, missing=[], residuals_after=[],
  teardown 0; reference_audit complete=true verdict=PASS.
- not run (by design): offline 639 suite, install rebuild, any sim relaunch —
  identity-reused frozen inputs per plan.

## Reviews 04:18 ruling (incorporated at closure, documentation-only)

Final T2 failure-window qualification is **blocked/incomplete**: failure bracket
305.85–305.86 s sim; all five required sensor-bag topics start ~318.7 s sim
(~12.8 s after the failure), so the required ≥10 s pre-window is absent
(root_timing_analysis/seed2_failure_window.json coverage_pass=false). Original
case flags preserved unchanged (capture_complete=true, missing=[], owner PASS
DECLARED_CASES_FINISHED). Reused GEN6 seed0/1 T2 windows likewise not labeled
complete. No extra run, no source repair; root's capture-only repair plan proceeds
after freeze release. REPORT.md/summary.json/STOP_ACK.md amended accordingly after
the terminal Result.

## Result

- pass

## Pointers

- docs/status/evidence/final_qualification/20261119/claude_g7/ (REPORT.md,
  summary.json, owner_result.json, capacity-2/, timing-capacity-2.json,
  artifact_inventory.json, STOP_ACK.md)
- docs/plans/FINAL_QUALIFICATION_G7_20261119.md

## Documentation normalization

Root normalized role metadata/required sections after evaluator StopAck; the archived original is in `docs/status/evidence/final_qualification/20261119/role_normalization/`. Product results and historical evidence were not rescored.
