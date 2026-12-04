# 2026-11-26 -- Compact placement evidence alignment

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the user-supplied certreserve placement/timing synthesis against current source and compact-placement g1 results. No product edits, simulation, replay or scored runs. This is a source/artifact review, not independent re-decoding of the six CDR chains.

## Decisions

- Separate certreserve mixed seeds (3/1/2 completed) from compact-placement8548c8c2 (coverage1 pass, original3 2/3, mixed not_evaluated). Current live has already run; compactness benefit is not established. Historical original3 and mixed-seed records are distinct; the six mixed targets do not amend original3 height claims automatically.
- CheckPreparedOperationV2.plan.world_from_settled_box is the issued settled target. Matching it to completed execution establishes adopted targets, not independent measured final physical poses. Six reported floor targets are consistent with the companion JSON; actual settled measurements require observation/physical reference. The plotting JSON is rounded and does not by itself establish a new exact-pose native validation.
- Atlas table at z[1.70,1.85) has reachable0/unreachable68/unknown72; at[1.85,2.00),0/14/126. Therefore no sampled reachable witness is not a hard mechanical ceiling or proof stacking is impossible. Artifact has payload.enabled=false,0.15m cells and four heading bins. Full payload/entry/retreat remain online authorities. Smoothed Gaussian/marching-cubes surface is display only, not a conservative admissible region. Four-view3D visualization is retained as a display preference.
- Current placement_frontier.eroded_xy_bounds already intersects fixed-height directed nominal and actual bound-release corners against normalized hull, including corner-specific chamfer Z. Both existing bound frontier and new compact_placements use it. Retained/nominal streams remain independent. Future pruning must identify source/binding/stage first; do not describe envelope-aware generation as entirely absent or a new hard gate as zero risk.
- planner.retain starts improvement only with an incumbent; planner.finish returns PLAN_READY with that incumbent when allowed by total deadline/cancellation. IMPROVEMENT_LIMIT alone is not refusal or capacity exhaustion. Audit search stop, final preparation result and execution result separately. Unused credits do not prove time was sufficient.
- Aggregate hull rejection count is not elapsed-time attribution. De-duplicate candidate/attachment identities, partition by generator and pre/post admission stage, and measure cheap rejects versus materialization/native/certification durations. The reported percentages and 70–100s steady-cycle figures have not been independently recomputed in this review and cannot be transferred to compact g1, whose original3 completed cycles were435.66/402.68s.
- Current priority: trace physical origin of seven late sensor occupied cells implicated by exact admission replay, then repair evidence/representation only if causally supported. In parallel specification work, evaluate certified compactness opportunity and per-source hull rejection cost before more pruning. No occupied clearing, margin shrinkage, atlas hard gate or scored rerun authorized by this note.
- External GPU/SIMD headline timings are not benchmarks on this robot, dynamic scenes and validation pipeline. No throughput/speedup conclusion adopted here. Cross-query certificates require exact geometry/map/attachment/robot/constraints identities or a qualified conservative change test; final-pose clearance alone cannot authorize reuse.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/certreserve_generation/claude_placement_viz/README.md`
- `docs/status/evidence/capacity_closure/20261125/certreserve_generation/claude_placement_viz/atlas_bands.json`
- `docs/status/evidence/compact_placement/20261126/REPORT.md`
- `docs/status/evidence/compact_placement/20261126/summary.json`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `src/luggage_planning/luggage_planning/joint_operation/atlas.py`
