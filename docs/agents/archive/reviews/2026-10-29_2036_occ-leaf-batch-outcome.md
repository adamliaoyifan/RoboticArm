# 2026-10-29 -- Leaf batching benefit decision

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User reports old 6f759022 read_nearest comparison, 20 passing tests, reverted leaf-bound batching, deterministic budget/deadline checks, and cache/work measurements. These results were not independently rerun in this review. Working tree still contains two modified distance implementation/test files; 6f759022 does not identify the experiment.

Reported five-repeat median wall/CPU: old 57.42ms, new 57.10ms, about 0.56% reduction. This small sample demonstrates no material benefit; it is not a formal performance pass. Computed point-cell pairs 110376 versus consumed 65897 means 44479 unused (40.3% of computed; total arithmetic 1.675 times consumed). Reported cache peak 24 leaves/37248 bytes should retain its precise measurement scope, not be renamed whole-process peak.

Decision: stop this batching direction; do not spend another formal campaign merely to confirm an immaterial gain. Preserve patch/tests/input/results as a negative experiment, not a production promotion. Do not reset or revert another agent's uncommitted changes. Correctness regression tests may be retained independently after review; batching and experimental instrumentation should not be implicitly bound into B.

Reported b0/b20 distance successful P95 77.8/69.2ms and missed schedules 2/2 remain failures. Propagation P95 919/957ms is within its P95 threshold for this run only; max, full classification and other gates are not supplied here, so no overall propagation or B pass is declared. No new causal attribution is justified by differences across runs.

Next bounded action, before another implementation: reuse existing fixed-input measurement to split distance thread CPU into hierarchy/heap, leaf geometry/membership, arithmetic and result construction, with nonoverlapping accounting and instrumentation overhead control. Choose only a measured dominant stage for the next proposal. No chunk-size sweep, approximate search, budget change, whole matrix or simulation authorized here. Keep missed scheduling as a separate measured failure; do not assume fixing distance alone removes it.

## Pointers

- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
- `docs/agents/reviews/2026-10-29_2021_occ-leaf-batch-review.md`
- `6f75902202081ee59077faac62289400adfb627d`
