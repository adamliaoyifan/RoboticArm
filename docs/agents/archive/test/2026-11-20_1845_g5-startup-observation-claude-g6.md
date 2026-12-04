# 2026-11-20 -- Startup observation acceptance EVAL g6

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: 3bade5782bb9ce23810c76d72afd1a4e074de785
- generation: 6
- plan_revision: 7a0b1385cedf8fa717abd5df9ab27fee86453260
- started_at: 2026-11-20T17:39:16+08:00
- completed_at: 2026-11-20T18:45:00+08:00

## Summary

Read-only g6. CP0 7463/7463 (pre+post), CP1 212 tests + 285/285 checks, CP2
STARTUP_READY first attempt. coverage1 reached the FURTHEST observed-only
boundary yet: observe_uld_aperture_aim executed (28.2s) and
qualify_initial_observation PASSED live (g5 view-coverage root cause
repaired in live behavior); physics_spawn passed; prepare searched 118.6s
and stopped bounded with PREPARE:SEARCH_INCOMPLETE (observed-only candidate
space insufficient — the g3-predicted limitation live-confirmed at prepare);
failure_stationary_capture held 25.0s and the failure window PASSED live
with zero reasons (g4/g5 capture defects live-exercised end to end).
reference_audit INCOMPLETE (process exit / empty contact stream /
last_contacts identity) — pre-execution-stop exemption applicability for a
prepare-search refusal left to reviews. Owner BLOCKED CASE_CAPTURE_INCOMPLETE;
original3 not launched (not_evaluated, no sample consumed). Timing coverage1
complete. Receipts note: 219 receipts / 193 integrated / zero keys in BOTH
g5 and g6 while qualification verdict flipped — recorded as fact for
engineering. No retry, no fallback, no edits.

## Requirement

Q-20261120-3 EVAL g6 per
docs/plans/G5_STARTUP_OBSERVATION_ACCEPTANCE_20261120.md.

## Pointers

- docs/status/evidence/g5_startup_observation_repair/20261120/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-20_1733_g5-startup-observation-claude-g6.md

## Pitfalls hit

- qualification PASS vs receipts-zero-keys discrepancy spans runs; do not
  infer map content from receipt counters alone — the product gate is the
  authority for qualification, receipts are the trace.
