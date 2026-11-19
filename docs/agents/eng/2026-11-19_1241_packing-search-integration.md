# 2026-11-19 -- Packing search integration

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: INTEGRATION
- base_revision: 163db8e8
- started_at: 2026-11-19T12:04:17+08:00
- completed_at: 2026-11-19T14:30:27+08:00
- generation: 1
- plan_revision: 7ae8f6a51619b4027149c0b85188592ef1fdf284

## Summary

Implemented O1–O6 and ran independent read-only G1 once. Engineering checks pass;
G1 product acceptance fails0/4 (original3=2, seeds0/1/2=2/0/1 completed boxes).
Measured repair then fixes repeated scene association, eager/discarded frontier
prefix and nested contact starvation. New artifact passes engineering; current
product efficacy/capacity remain not_evaluated. Integration outcome is blocked
on unmet product gates and an explicit next-generation scored-budget decision.

## Requirement

Execute approved7ae8f6a5 without changing physical safety or using future cargo;
freeze evidence, obtain independent evaluation, diagnose failures, preserve
no-retry budget, and consolidate results. Repair scope follows9fd6fa0b.

## Changed

Geometry admission precedes scene construction; request-owned contact and binding
contexts, lazy resumable frontier, actual-geometry boundary/interior pairing,
80/20 floor/upper scheduling, exact replay evidence, candidate/branch accounting
and full timing ledger. Current correctionbfd0007d preserves pair/contact work
through the outer scheduler. Architecture and existing regression-closure skill
carry behavioral counterexamples. Unrelated dirty work remains untouched.

## Verification

- G1 artifactd8f60324:1,057 parents+153 subtests; build15/install279;
  independent campaign original3 2/3, mixedfirst3 2/3,0/3,1/3, allcompletecaptures.
  Final7,439-file audit drift0; evaluator StopAck received; no G1 retry/rescore.
- Repairedbfd0007d actual bytes:1,083 collected=executed parents+153 subtests,
  0fail/error/skip;15-package build no concurrentchanges;279/279 install parity.
- Exact component inputs,3alternatingpairs: binding decode8→1/medianratio.139;
  frontier first128 identical/constructions51,238→129/medianratio.372.
- Same production preparation/planner opportunity counterexample fails on G1,
  passes repair with unchanged cap8. Phase handoff and cap2 pair preserved.
- Measured S20 accepted-contact deep branch certifies six legs15.132s,
  complete native CDR audit/clean children. This is not full prepare/execution.
- One unscored startup43.905s passes; final protectedfiles7,442/drift0.

## Result

Blocked for overall product acceptance, despite passing engineering repairs.
G1 product result remains FAIL; new artifact product gate, fullpipeline speedup,
capacity and incomplete historical full-request ablation are not_evaluated.
No runnable generation2 evaluator dispatched; its complete proposal is ready.

## Pointers

- `docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`
- `docs/plans/PACKING_SEARCH_REPAIR_20261119.md`
- `docs/plans/PACKING_SEARCH_EVALUATION_G2_PROPOSAL_20261119.md`
- `docs/status/evidence/packing_search_optimization/20261119/REPORT.md`
- `docs/status/evidence/packing_search_optimization/20261119/repair_g2/REPORT.md`
- `docs/status/evidence/packing_search_optimization/20261119/repair_g2/summary.json`
