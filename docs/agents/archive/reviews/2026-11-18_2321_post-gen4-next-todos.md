# 2026-11-18 -- Proposed next work after GEN4 and offline optimization

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion proposal requested by the user; no new runnable generation or scored
campaign is dispatched. Current source is `7859b18a4a44daf4dcc6e1370cf3dc5ff63a67f0`.
GEN4 completed three boxes (driver THREE_BOX_PASS), but its exact selected
acquisition evidence is incomplete. The offline optimization passed 156 tests,
12-package build and 266 install checks; it did not determine the historical
color-image loss or qualify the current source in a new live campaign.

## Proposed sequence

1. Trace actual selected-input producer, preprocessing, consuming callback,
   capture reception, eviction, freeze and audit identity. Confirm which raw
   inputs the selected operation consumes and why each is required. Preserve
   exact-input and fail-closed semantics while investigating. Matching case
   identity alone does not supply a missing acquisition image.
2. Qualify current receiver diagnostics and add only missing bounded producer
   records needed to distinguish publication, reception, eviction and freeze
   order. Preserve stamp, domain/generation and local monotonic ordering;
   cross-process timing requires an explicit shared-clock argument. Use a
   capture-focused non-scored diagnostic procedure before a scored campaign.
   A missing trace remains unknown rather than proving transport loss.
3. Repair the demonstrated boundary with behavioral healthy and negative
   controls. Delayed callback, absent exact image, eviction and incorrect
   identity must be distinguishable; adjacent images cannot fill exact input
   gaps. Do not increase retention/timeouts or introduce a second evidence
   authority without a demonstrated mechanism and ownership decision. Measure
   capture cost under the chosen workload before claiming live adequacy.
4. After diagnosis and any repair, freeze a prospective GEN5 read-only plan for
   Claude with current source/install identity, affected gate closure, bounded
   rehearsal, evidence completeness and one new three-box campaign. Retain
   GEN4 unchanged. Freeze the complete input matrix, counts, resource budgets,
   commands and verdict rules before dispatch; this discussion is not that plan.
5. Once scoped integration qualifies, resume the original packing-density
   diagnosis. Bind archived three-box code/config/map evidence separately from
   current code; produce candidate-fate, margin and timing analysis, then obtain
   the previously required user review before changing packing behavior.

Hardware executor and 27 pending frame migrations remain visible separate
debts outside this O/RGB-D composition. Native attachment/ownership work has
finite behavioral coverage and a successful GEN4 attachment witness; do not
reopen it solely because a separate collector boundary failed. Whole-project
qualification and population reliability remain unestablished.

## Pointers

- `docs/status/evidence/post_refactor_acceptance/20261118/attempt04/REPORT.md`
- `docs/status/evidence/acceptance_repair_optimization/20261118/REPORT.md`
- `docs/status/evidence/acceptance_repair_optimization/20261118/summary.json`
- `docs/agents/discuss/2026-11-18_1903_post-refactor-acceptance-claude-g4.md`
- `docs/architecture/validation.md`
- `.agents/skills/elfin-regression-closure/SKILL.md`
