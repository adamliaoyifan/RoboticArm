# 2026-10-23 -- COST-CORE implementation plan review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Implementation proposal needs correction before DTO freeze. Reviewed exact fd8f57a1 source, not primary master. Scope isolation and stateless immutable architecture remain appropriate. No implementation or simulation authorized by this review beyond the existing task.

## Findings

1. P1: Baseline discovery is inconsistent with fd8f57a1. OccupancyMapStore exists (occupancy_map_store.py:319); AttachmentGeometry exists (st09_contracts/attachment_geometry.py:15); scripts/g3 exists. Re-audit imports and source paths in the implementation worktree. Relative product diff from b7ac4371 is indeed only the isolation test, but that does not validate discovery performed elsewhere.
2. P1: PlacementPayload must consume full existing AttachmentGeometry, not AttachmentRecord plus independently supplied conservative_wdh and a translation labelled both tool and container. Preserve both translations/quaternions and binding digest. Use box_pose_at_conservative for prediction geometry; support_layer_z+measured_h is not generally the nominal top when the conservative bottom/centre differs. Per-axis size comparison does not prove geometric containment across rotated or shifted frames.
3. P1: Adjacency compares neighbor top with candidate nominal predicted top, not candidate support_layer_z. Current formula rewards adjacency to a supporting-level surface and misses equal-height side neighbors. Add equal-height floor boxes and stacked boxes as discriminating fixtures.
4. P1: solve_placement/generate_candidates truncate by top_n (default 8; solver lines394,954). Benchmark and fixture adapters must explicitly request full enumeration and assert totals match. ranked_feasible_candidates converts max_candidates to int: infinity is invalid; use finite full candidate count. Do not benchmark a truncated set and label it full.
5. P2: before values can depend on candidate support layer; F/P caches may only be shared for identical layer, payload, orientation/rasterization and policy. K must be known usable exposed plane, not all known cells or occupied underlying footprint. Candidate nominal predicted footprint/top must be applied consistently to height/state/ledger used by clearance checks, in local data only. Existing unknown outside the explicit prediction must remain unknown; forbidding prediction inside every formerly unknown footprint would contradict the allowed floor-prior candidate case.
6. P2: Use explicit policy values, not hard-coded support_ratio=0.6 or clearance=0.05, for future-window evaluation; importing private helpers alone does not reproduce full oracle gates. Compare optimized results to existing solver/validator semantics as well as an independent exhaustive oracle; prevent both implementations sharing the same mistaken helper.
7. P2: Synchronize dispatched base revision change before claim (new generation if already claimed); preserve exact plan b976fe53 and add a bounded base-change record. pytest piped to tail requires pipefail and durable full log, otherwise failure may exit zero. Claimed runnable role notes require full task metadata and Requirement/Changed/Verification/Result sections, not the common acknowledgement schema.

## Pointers

- fd8f57a1:st09_contracts/attachment_geometry.py
- fd8f57a1:src/luggage_perception/luggage_perception/occupancy_map_store.py
- fd8f57a1:src/luggage_packing/luggage_packing/placement_solver.py
- docs/agents/discuss/2026-10-23_1813_placement-cost-core-g2.md
- /tmp/elfin-placement-cost-dispatch/docs/plans/PLACEMENT_COST_PARALLEL_G2_20261023.md
