# 2026-10-04 -- ST09-I remaining-work execution plan

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested a concrete optimization and execution plan after B/C/D/A
landed. Verified clean candidate `99948e4` (`5a9ab4b` implementation) and
the new evidence's root-digest/inference fields. Wrote a bounded continuation
plan: narrow G0 repairs, one fresh install, one-box physical success, then
three-box M3; reuse the exact Python prefix instead of rebuilding/archiving
it each iteration. Defined failed-case triage, selective verification,
candidate invalidation, capture budgets and I/R ownership boundaries.
No production changes, claim changes, dispatches, builds or simulation runs.

## Requirement

Improve agent efficiency without lowering ST09 acceptance or introducing
another planning path. Preserve the claimed task's owner/generation/plan
revision. The new document guides remaining execution, not new authorization
for scored INTEGRATION or hardware motion.

## Verification

- Candidate git status clean; HEAD `99948e4` confirmed.
- Read exact S5 SUMMARY and semantic proof fields, runner CLI, old plan I/R
  sections, current goto test and portal-proof implementation.
- `bash scripts/check_agent_contract.sh`: exit 1, ten existing format issues
  in four pre-existing PD/I notes (1725 PD dispatch, 1835 PD acceptance,
  1658 I role note, 1855 PD role note). No reported finding in this new note.
  Those other-owner notes were not modified. No runtime revalidation claimed.

## Pointers

- `docs/plans/st09_i_finish_execution_20261004.md`
- `docs/agents/discuss/2026-10-02_1643_st09-i-production-integration-claude-g2.md`
- `docs/agents/reviews/2026-10-04_0008_st09-i-cda-progress-audit.md`
