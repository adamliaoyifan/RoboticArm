# 2026-10-17 -- Paired prior benchmark accounting

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 73155530 implements the missing benchmark CLI's manifest validation, alternating 30-pair schedule and raw-sample analysis. Six measured workload labels must cover two snapshots times central/offset/infeasible and two pickup orientations. Artifacts are SHA256 checked. Samples pin runtime/install/hardware/profile/budgets, retain timeouts/errors, require complete planner/prior process-tree resource metrics, and cannot pass with lost feasible cases or failed safety/certification. Missing evidence is not_evaluated; duplicates/malformed workload matrices are refused. Reports include per-case medians/linear p95, paired exposed deltas, pooled warm latency, preparation, zero-overlap and measured-overlap cost.

Eighteen behavioral tests pass including CLI artifact tampering, incomplete campaigns, mixed runtime, missing metrics, cache misses, tail regression and infeasible transport errors. Planning package build and diff check pass; worktree clean. All inputs exercised here are synthetic unit fixtures, no formal performance samples or speedup claim. The CLI is a scheduler/analyzer, not a native timing collector. Instrumented paired runner, frozen real workloads and original functional gates remain; do not claim the complete benchmark deliverable from this tool alone. Goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/benchmark.py`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/BENCHMARK.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/prior_benchmark.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_prior_benchmark.py`
- `docs/status/evidence/placement_prior/g1/benchmark_accounting01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
