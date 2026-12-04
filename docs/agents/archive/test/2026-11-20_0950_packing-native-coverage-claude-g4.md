# 2026-11-20 -- Packing native coverage repair frozen EVAL g4 (original3 execute fault)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- revision: b416fe72efa1ea2828612bec0be42b35962a8dd6
- generation: 4
- started_at: 2026-11-20T09:31:00+08:00
- completed_at: 2026-11-20T09:47:28+08:00

## Summary

Read-only g4 qualification of the native coverage repair (`b416fe72`,
7450 frozen hashes verified pre and post, drift 0). Queued the sim slot
behind an external `elfin_e2e` GPU batch until it exited; rehearsal
`STARTUP_READY` first attempt. The scored original3 launch stopped in box1
EXECUTE: `RuntimeError:EXECUTE:CARRY_FAULT:BOUND_NATIVE_ADMISSION_REQUIRED`
(`motion.py:154` execute-time admission revalidation refused the `PLAN_READY`
plan, no fallback), `completed_boxes=[]`. Owner BLOCKED by
`CASE_CAPTURE_INCOMPLETE` (required failure sensor window missing;
`failure_window` INCOMPLETE `T2_FAILURE_STAGE_MISSING`; 514MiB sensor bags and
the full 1132-record `CARRY_FAULT` execution journal preserved). seed0/1/2
never launched, not_evaluated. Report argv FAIL preserved; timing argv run
for original3, coverage complete. No retries, no product/test/config/tool/
install edits; g3 FAIL 1/3 and older verdicts unchanged.

## Requirement

`Q-20261119-10` per `docs/plans/PACKING_NATIVE_COVERAGE_ACCEPTANCE_20261119.md`
inherited from `PACKING_SEARCH_COVERAGE_ACCEPTANCE_20261119.md` at `9fb6c5bf`.

## Evidence

- `docs/status/evidence/packing_native_coverage_repair/20261119/evaluation/claude_eval/`
  (REPORT.md, `owner/result.json`, `packing_search_report.json`,
  `original3-timing.json`, `original3/`, `rehearsal/`)
- Thread: `docs/agents/discuss/2026-11-19_2235_packing-native-coverage-claude-g4.md`

## Pointers

- `docs/agents/reviews/2026-11-20_0956_packing-g4-admission-review.md`

## Pitfalls hit

- External-workspace GPU jobs are not sim residuals but still block a clean
  scored slot; queue by run-budget deadline instead of contending (11.1GiB
  held vs ~19GiB historic sim peak on a 32GiB GPU).
- Owner classification surfaces capture incompleteness before
  `execution_failed`; both facts must be reported, not just the CampaignError
  string.
