# 2026-12-09 -- Planning STEP 1–4 acceptance review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the user-supplied STEP 1–4 against current source and completed P0–P3 evidence. This is a contract review, not implementation or experimental acceptance. No src/install changes or simulation. Primary checkout at inspection: 56c46367, jerk5-observed-placement, with unrelated dirty coordination files; accepted P1 integration is isolated at /tmp/elfin-planning-closure (7a76c450).

## Required clarifications before scored execution

1. **Wide-phase floating-point equivalence.** b057e729 caches world half-extents. Preserve the existing centre-difference comparison and arithmetic order when batching, rather than assuming separately rounded min/max endpoints are bit-equivalent. Broad-phase false positives may proceed to original SAT; false negatives are forbidden. Preserve every collision record, object/phase order and checked/deferred counts, not only the first collision. Include empty indices, rotated boxes and nextafter boundaries. The proposed 99% rejection rate is a hypothesis, not a result.
2. **Budgets and performance objectives.** Existing improvement deadline is now + remaining/2. Faster work may increase explored work while leaving total wall near that deadline. Measure fixed-work CPU separately from fixed-budget layout/coverage and return latency. S1 microbenchmark improvement does not imply proportional whole-request latency improvement. A0's 37.02 s is the aggregate of 12 historical observation postprocess attempts, not a run03 preparation stage or guaranteed reclaimable time. Splitting freshness and generation must remain within the original caller deadline, including final freshness/validation and fallback work.
3. **Pruning proof.** First implement score factorization/cache without pruning. A later independent pruning variant must prove an optimistic bound on the actual full comparator, including motion tie-breaks and alternate grasps. Strictly dominated geometry alone does not establish every bound alternative is dominated. Record bound, incumbent identity, rejected scope and comparator version; unknown or equal bounds do not prune. Final selected certified quality must not regress; total intermediate certificate count may legitimately decrease when dominated work is skipped and is not an appropriate unconditional equality requirement for that variant.
4. **Memory acceptance conflict.** Separate accounting-algorithm change (same representation: accounting and resource-stop equivalence) from compact-path representation (new footprint: limit may legitimately occur later). Requiring unchanged SESSION_RESOURCE_LIMIT trigger while reducing charged storage is contradictory. Retain the 1 GiB cap and protected-dependency/eviction policy, validate actual ownership and alias immutability, and explicitly measure changed bytes/stops. ndarray setflags alone is insufficient if a writable backing owner remains exposed.
5. **Native experiment matrices.** 4.1a's 529×2 seeds×2 planners=2116 calls is explicit; 4.1b still needs a fixed seed set, planner and repetition order before execution. Each algorithm control must use the same original validation model and allowances. A single finite matrix establishes observed regressions, not a universal zero-regression guarantee. Fine-grained profiling needs a separately quantified instrumentation overhead; do not compare instrumented search time directly with an uninstrumented control. Profiling FCL internals may require instrumenting that library, rather than assigning total collision time to narrow phase.
6. **Evidence completeness.** capture_complete/replay_possible must be computed per workload, with required artifacts/hash checks and explicit missing fields; do not pre-fill true. A source-drained 17636-call sequence is not automatically the actual run03 sequence. Freeze occurrence identities and assert completeness before claiming full-input equivalence. Fix RSS measurement procedure and repeat aggregation in advance; do not retrospectively waive the existing P2 +0.346% RSS failure. Amdahl bounds need a fixed-work, nonoverlapping timing boundary and a named remaining unchanged fraction; they cannot be carried unchanged into a different search workload.

## Sequencing

Preserve STEP 1→2→3→4. Within steps use independently reviewable changes: A0 budget / accepted P1 base / vectorized broad phase; profiling / score reuse / proven pruning / deduplicated-only; accounting / compact paths; native single-factor matrices. Build only an isolated prefix. Observation diagnosis is complete but the mixed-voxel erosion correction and new multi-box capture remain unverified, so G4 stays closed. No merge into master/main install on the strength of this review.

## Pointers

- docs/status/PLANNING_P0_P3_CLOSURE_20261209.md
- docs/status/PLANNING_A0_BASELINE_20261208.md
- docs/status/RUN03_TOP_EROSION_ROOTCAUSE_20261209.md
- src/luggage_planning/luggage_planning/joint_operation/target_geometry_prefilter.py
- src/luggage_planning/luggage_planning/joint_operation/search_schedule.py
- src/luggage_planning/luggage_planning/joint_operation/batched_planner.py
- f34aae9e
- b057e729
