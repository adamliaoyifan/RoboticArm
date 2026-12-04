# 2026-10-23 -- Layout parallel ownership recommendation

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed plan fc7c704b and the active OCC-CROP thread. Recommend a separate Claude-owned pure layout-cost/ranking implementation, not parallel edits to mapper, ROS services, solver wiring or shared launch files. This is a scope recommendation, not a runnable dispatch or simulation authorization. The existing plan assigns all stages to Codex and declares dispatch_ready=no; preserve it and supersede the relevant ownership/dependency requirements in a higher-generation dispatch before implementation.

The OCC task currently owns preprocessing and update-performance work. Its thread reports implementation and synthetic/service tests, with measured deployment replay still not_evaluated. Neither its worktree HEAD nor this report implies completion of all GRID/CONTRACT requirements.

## Proposed Boundary

- Claude: placement_layout_contracts.py, placement_layout_cost.py, placement_ranking.py and their focused pure-Python tests/fixtures. Consume immutable snapshots and existing Attachment geometry; never generate another envelope or mutate map/candidate geometry.
- OCC Codex: existing claimed crop/update/store scope, without unrelated layout edits.
- Integration owner: snapshot/message adapters, GetPlacementSceneV2, ComputePlacementV2, solver/atlas integration before top_n, driver/launch/config wiring, coordinated builds and final acceptance. Name this owner before dispatch.
- Freeze the DTO contract first in one owner commit. Pure algorithm work may then proceed against explicit fixtures without waiting for ROS services. Fixtures do not certify live map identity, hard-gate wiring or whole-request latency.
- Clarify fragmentation as unusable free-space area versus infeasible center area; they are not interchangeable. Freeze orientation union, connected-region rules and normalization before implementing the formula. Reuse existing support/hull semantics rather than independently inventing hard gates inside cost.

## Acceptance

Use plan sections 6 and 9A: adjacency ordering, unknown-support preservation, immutable inputs, deterministic order across ten permutations, top_n prefix consistency and disabled-policy legacy ordering. Pure tests cannot close integrated top_n/atlas/service gates; retain these for integration. Measure component costs on the plan's 0/5/20-box, three-resolution fixtures with three warmups and thirty measured repetitions; report them separately from full ComputePlacement p95/max and RSS gates. No synthetic result substitutes for final product evidence.

## Pointers

- fc7c704b:docs/plans/PLACEMENT_GRID_LAYOUT_COST_20261023.md
- docs/agents/discuss/2026-10-23_1718_occ-crop-g1.md
- /tmp/elfin-master-pack-baseline-g3/docs/architecture/placement.md
