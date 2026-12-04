# 2026-11-20 -- G4 evidence acceptance EVAL g5 (coverage gate refused)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: 58888142eeea58c487655363dbb9fab49022b5e7
- generation: 5
- plan_revision: 58888142eeea58c487655363dbb9fab49022b5e7
- started_at: 2026-11-20T14:45:35+08:00
- completed_at: 2026-11-20T15:30:00+08:00

## Summary

Read-only g5 acceptance. CP0 pass (7456/7456 frozen, pre+post drift 0),
CP1 pass (103/283/40), CP2 STARTUP_READY first attempt. CP3 coverage1
(observed-only, one-box full-cycle authorization) REFUSED at ~60s:
INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP (stop observation_insufficient,
0 boxes) — observed-only cold start with the existing view sequence cannot
establish an observed map; live confirmation of the g3 observation-coverage
prerequisite. No InitializeEmpty/declaration receipt (policy held); argv
verified observed-only. Original3 gate held: never launched, not_evaluated,
no sample consumed. Capture repair engaged live (no T2_FAILURE_STAGE_MISSING;
stage found, window triggered) with a NEW measured limitation: pre/post
windows content-short on all five topics. Owner BLOCKED CASE_CAPTURE_INCOMPLETE
(REFERENCE_AUDIT_INCOMPLETE + short sensor window); 341MiB evidence preserved;
0 residuals. No retry, no fallback, no edits.

## Requirement

Q-20261120 row per `docs/plans/G4_EVIDENCE_ACCEPTANCE_20261120.md`.

## Pointers

- `docs/status/evidence/g4_evidence_acceptance/20261120/claude_eval/REPORT.md`
- Thread: `docs/agents/discuss/2026-11-20_1443_g4-repair-acceptance-claude-g5.md`

## Pitfalls hit

- coverage1 failure window short-content is a topic-level T2 verdict now
  (per-topic PRE/POST_SHORT), distinguishable from the g4 stage-missing
  defect — read `reasons[]`, not just the verdict.
