# 2026-11-20 -- G8 snapshot cache acceptance EVAL g8

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: 6ec2ab2a7f34e473020b7fcfa16d3bba2e07050f
- generation: 8
- plan_revision: c8e4fd15edc4ba14bd0cabba3e1a074139604e04
- started_at: 2026-11-20T22:51:35+08:00
- completed_at: 2026-11-20T23:30:00+08:00

## Summary

Read-only g8. CP0 7494/7494 (pre+post), CP1 268+285, CP2 STARTUP_READY.
**The g7 cache defect is fixed live**: the recorder admission gate PASSED
(2GiB ring retains ≥10 sim-s where 512MiB could not) and the failure window
PASSED with zero reasons on a live terminal refusal. coverage1 advanced one
stage further than g7 and refused at observe_uld_aperture_aim after 10.1s:
MoveGroup RRTConnect "Planning timed out 10.0s>=10.0s" -> error -6
(TIMED_OUT) ACTION_STATUS 6 (ABORTED). TIMED_OUT is non-retryable by the
bounded-observation contract (only empty INVALID_MOTION_PLAN aborts retry),
so the single attempt correctly terminal-refused. Comparison with g6 (same
goal solved on its second attempt after a fast first-plan failure) shows the
view-pose planning problem is marginal at the 10s/attempt budget under the
ULD-enclosing guard scene — a product/planning finding, not a capture
defect. original3 not_evaluated (zero boxes, no sample); lidar_evidence
not_evaluated (needs started prepare). 2.3GiB case evidence preserved;
0 residuals; no retry/edits; g7 verdicts untouched.

## Requirement

Q-20261120-5 per docs/plans/G8_SNAPSHOT_CACHE_ACCEPTANCE_20261120.md.

## Pointers

- docs/status/evidence/g8_snapshot_cache_repair/20261120/claude_eval/REPORT.md
- Thread: docs/agents/discuss/2026-11-20_2249_g8-snapshot-cache-claude.md

## Pitfalls hit

- MoveItErrorCodes -6 is TIMED_OUT (not PLANNING_FAILED=-1): check the
  installed enum, not memory. The retry matrix keys on exact codes — a
  TIMED_OUT abort is deliberately terminal.
- Marginal planning budgets express as cross-run randomness (g6 attempt-2
  solve vs g8 attempt-1 timeout); compare same-goal attempts across
  generations before calling it a regression.
