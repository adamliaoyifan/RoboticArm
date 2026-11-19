# 2026-11-19 -- Packing search measured repair integration

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: MEASURED-REPAIR
- base_revision: 9fd6fa0bca571cf2f02cc2eee5edcbde3ebab7c4
- generation: 1
- plan_revision: 9fd6fa0bca571cf2f02cc2eee5edcbde3ebab7c4
- started_at: 2026-11-19T14:03:15+08:00
- completed_at: 2026-11-19T14:30:27+08:00

## Summary

R1/R2/R3 engineering repair passes atbfd0007d plus captured working bytes. New
product efficacy is unscored; G1 remainsFAIL. No safety or budget changes.

## Requirement

Implement request-owned association, resumable bounded producer and verified
contact opportunities per measured repair plan9fd6fa0b, then full offline,
installed and measured-input native verification. New scored generation needs
its explicit budget decision after concrete repair; no G1 retry/rescore.

## Changed

Root owns candidates/preparation/search_schedule integration, behavioral tests,
timing coverage, architecture and regression-closure skill. FRONTIER g3 owns
lazy cursor/pair dedup (93e0fe8b,475d8377); CONTACT g2 independently verifies R1
(b9584c6b). Shared pending128 windows prevent multi-consumer loss; work groups
keep each ranked target pair across verified contacts without changing native
caps. Nominal fallback cannot jump an unchecked frontier suffix.

## Verification

1,083 parent IDs exactly equal collection/execution;153 subtests pass;0fail/error/
skip.15-package build passes,279/279 installed checks. Actual preserved S20 deep
branch six-leg native certification15.132s, complete audit/teardown. One startup
rehearsal43.905s, no productunits.7,442 final protected identities unchanged.
Actual fixed-work3-pair medians: binding1.016226→.140915s (8decodes→1); frontier
.547027→.203283s (51,238constructions→129), equal outputs/first128 decisions.
G1 counterexample fails, current passes with cap8;cap2,256refusal continuation,
48pending-work identities and midgroup layer suspension pass.

## Result

Pass for engineering repair only. Further product evaluation/capacity remain
not_evaluated. Complete frozen generation2 proposal has dispatch_ready=no and
control=stop pending a new scored-budget decision.

## Pointers

- `docs/plans/PACKING_SEARCH_REPAIR_20261119.md`
- `docs/plans/PACKING_SEARCH_EVALUATION_G2_PROPOSAL_20261119.md`
- `docs/status/evidence/packing_search_optimization/20261119/repair_g2/REPORT.md`
- `docs/status/evidence/packing_search_optimization/20261119/repair_g2/summary.json`
