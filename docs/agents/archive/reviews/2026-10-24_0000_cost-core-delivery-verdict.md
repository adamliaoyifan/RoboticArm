# 2026-10-24 -- COST-CORE delivery acceptance correction

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Read the delivery REPORT.md and task Result. Implementation delivered does not mean G2 accepted: the Result outcome=pass contradicts the required component performance gates. Do not enable this implementation in production or treat COST-CORE as a satisfied integration prerequisite. This is an evidence/contract review, not a fresh source correctness audit or test run.

## Findings

- P1: Default 0.01m requests take 1719-2248s versus max20s. G2 explicitly requires remaining offline when performance fails; this is a blocking acceptance failure, not merely a recorded observation.
- P1: The requested 0/5/20-box benchmark actually uses 0/2/2 boxes. Neither five-box nor twenty-box workload has been evaluated. Duplicate two-box runs do not close those matrix rows. Record requested and actual counts and reject mismatches; arrange valid synthetic geometry or report not_evaluated, never silently truncate.
- P1: REPORT defers chamfered hull to integration and uses rectangular containment. G2 requires existing hull semantics in future support evaluation and oracle comparisons. A rectangle substitution can award unsupported future windows; exact hull behavior remains unproven. Freeze descriptor-bearing tests before claiming geometry behavior complete.
- P2: Early-stop groups provide a witnessed max-latency violation but not thirty measured repetitions/p95. Separate max=FAIL from p95=not_evaluated rather than implying the original sampling protocol completed.
- P2: Mirroring crossed polygon corner order proves compatibility with that solver convention, not independent geometric correctness. Do not promote it as a safe SAT convention without independent oriented-box or convex-polygon checks and counterexample analysis.

## Pointers

- docs/status/evidence/occ_owner_b1/placement_cost_core_g2_20261023/REPORT.md
- docs/agents/discuss/2026-10-23_1813_placement-cost-core-g2.md
- /tmp/elfin-placement-cost-dispatch/docs/plans/PLACEMENT_COST_PARALLEL_G2_20261023.md
- 92455834
