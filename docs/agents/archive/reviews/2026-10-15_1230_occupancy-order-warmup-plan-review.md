# 2026-10-15 -- Occupancy ordering and startup warmup plan review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the supplied plan against the current primary workspace, including
existing uncommitted placement changes. No product files changed and no tests
or simulations ran. The plan needs revision before implementation.

1. Candidate generation already consumes current box dimensions and a 2.5D
   support height field, then applies hull/overlap/support constraints. Peak
   compactness rewards low placement, not lateral compactness or gap filling.
   The proposed change ranks existing feasible candidates; it does not create
   continuous gap-fitting candidates or prove endpoint/path reachability.
2. SelectPlacePathV2 and place_service.request_dict do not carry placed boxes
   or placed_wdh_flat. The proposed data dependency is unavailable on this
   typed path. Use a declared request-frozen occupancy representation or add
   explicit transport with identity/version/frame contracts. An empty commit
   ledger is not an empty measured occupancy map.
3. Production injects an atlas_prior callable even when the atlas is absent.
   Unknown candidates occupy both tier 4 and tier 6. A None-callable fallback
   and tier-6-only ordering do not cover the stated no-atlas use case.
4. Lexicographic sliver-minus-backing overrides every subsequent quality and
   route-distance criterion even for arbitrarily small differences. Backing
   must use the union of actual tangential overlap lengths, not entire edges
   activated by any nearby object. Partial vertical overlap is not equivalent
   to same-layer placement. Chamfer walls require the actual clipped hull.
   Three backed sides do not in general imply a backing score near one.
5. A catalog minimum side does not prove a residual region is unusable, and
   penalties must distinguish mandatory safety gaps from avoidable slivers.
   Grid stride and top_n can exclude a geometrically fitting candidate. Ranking
   cannot recover it. No new heuristic should become a rejection gate.
6. The node calls _runtime_atlas and constructs the producer before
   plan_place_route starts its budget clock. Merely constructing a producer
   does not call its lazy atlas prior. Startup warmup can reduce cold service
   latency; the claimed recovery of route budget is unproven on this path.
   Initialization needs a single shared future/state, bounded failure handling,
   runtime identity readiness, and protection against duplicate construction.

Suggested bounded implementation scope: first record actual tier distribution
and per-stage timing for the failing second-box request; then benchmark score-only
ordering against one occupancy-aware variant on the same frozen candidates.
Keep packing quality in the packing module and transport explicit features if
needed; route selection owns attempt ordering and route-cost considerations.
Preserve legacy behavior explicitly when features are unavailable, rather than
assuming zero feature values reproduce the old key.

Acceptance must include invariant candidate membership, no changed safety
thresholds, typed-boundary occupancy transport, measured occupancy with no
ledger entries, both unknown tiers, missing atlas, rotated transforms, chamfer,
partial edge overlap, stacked boxes, mandatory gaps, and deterministic ties.
Warmup tests must exercise concurrent first requests, late identity arrival,
initialization failure and separate readiness wait versus route timing.
Synthetic preferred-order assertions alone cannot establish faster planning.
Freeze a workload, baseline, repetitions, success/noninferiority criteria and
time/attempt-count targets before dispatch; preserve per-candidate order,
feature values, rejection reasons, winner rank and end-to-end timings.

## Pointers

- src/luggage_packing/luggage_packing/placement_solver.py
- src/luggage_planning/luggage_planning/route_producer.py
- src/luggage_planning/luggage_planning/route_producer_factory.py
- src/luggage_planning/luggage_planning/place_service.py
- src/luggage_planning/scripts/trajectory_selector_node.py
- src/luggage_msgs/srv/SelectPlacePathV2.srv
- src/luggage_msgs/msg/SurfaceContractV2.msg
- docs/architecture/placement.md
