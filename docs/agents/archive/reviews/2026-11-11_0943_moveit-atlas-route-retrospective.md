# 2026-11-11 -- MoveIt atlas and routing retrospective

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requests a comprehensive existing-logic review before further optimization, scoped to MoveIt. No code behavior changes, dispatch, simulation, benchmark, or cuRobo work. Audit is of current shared working-tree source at HEAD `599bf289f66d9474b8117eb47f6d58c40d00587f`, not an assertion about a running process's installed module or parameters. Inspection JSON preserves sampled artifact identity and relevant source hashes. Previously supplied live rejection counts remain user-reported.

## Current logic and findings

1. Standard placement: `generate_candidates` enumerates footprint windows using measured dimensions/surface and support/hull/overlap constraints; sorts and truncates before `solve_placement` invokes the atlas hook. Thus atlas filtering reduces downstream attempts but does not avoid the preceding full enumeration and can exhaust a retained prefix without exposing the rest.
2. Structural search: `placement_structural_candidates` proposes payload-size-offset hull/plateau/neighbor boundary points and bounded intersections. `PlacementSearchSession` supplies structural batches followed by lazy grid fallback. The legacy node branch is guarded by `structural_search=False`; `_structural_result` creates a local session and returns only its first batch. No production `next_batch` continuation caller was found. Current `_handle_v2` directly invokes ordinary `solve_placement`, bypassing that structural switch. Therefore existence of these modules does not establish live savings.
3. Region acceleration is a separate integration lineage: `candidate_windows`/`region_fast_path` are absent from current node/solver. The indexed integration thread reports verified satellite integration but unlanded/default-off status; exact integration commit `17a01233442ab25daa99c272565e5a0fc646e4c8` is not an ancestor of current HEAD. Do not merge or enable as part of this review.
4. `FreeSpaceModel` is an offline/legacy path per architecture, not the live Humble node. Background prior's `enumerate_placements` directly calls ordinary `generate_candidates`; prior caching/tool screening is not full-arm route caching.
5. Update atlas: unloaded contact-frame 0.15 m/four directed yaw samples, opening-connected wavefront, up to three distinct paired contact/transit seeds. Artifact contains 2581 seeded cells: 436 with one, 822 with two, 1323 with three. It also stores transit targets/lifts. Builder fixed-seed repairs run only when connected warm starts yield no candidate, so the three-slot cap does not ensure systematic branch coverage.
6. Height coverage: highest two layer centres (1.775 and 1.925 m container-absolute) have zero reachable/marginal cells. Builder rejects contact Z >= 1.70 m via `INTERFERENCE_TOOL_Z`; default carry cap is 1.55 m. Grid extent to 2.0 m is not useful seed coverage to 2.0 m. These restrictions need cell-specific evidence before any change, not blind removal.
7. Consumer gap: production factory uses `prior_for_targets`, which collects contact seeds at synthesized release targets. It does not consume the YAML motion `seed_set=transit` through that function. Initial `_prepare_candidate` uses current-state/fixed tool-down starts; paired atlas transit branches/targets are not directly used for anchor preparation. `seed_chain.chain_report` has tests but no production caller found. Its joint-distance heuristic is not path certification.
8. Query difference is real in source: placement uses box-top contact; route target synthesis incorporates measured attachment and release gap. Align contracts and compare exact per-candidate queries rather than erasing a legitimate physical offset.
9. Routing already includes status/depth/seed ordering, seed-refinement miss deferral, alternative target ladders, payload endpoint screening, measured corridor height, direct-first/lazy staging, frontier-conditioned IK, same-branch preference/backtracking, failure memoization, request budgets, whole-route certification, and bounded replanning after qualifying certification failures. More slot filtering cannot by itself solve shared bad portal/anchor branches.
10. Graph persistence exists: GraphStore stores full timed trajectories as candidate edges on load; grid search reuses verified edges within scope. Production factory constructs a new RouteGraph and has no GraphStore load/save wiring. Request start clears request-scoped nodes and incident edges deliberately to prevent old anchor combinatorial growth. Persistent experience should be separate from active request search state.
11. Stored-edge adapter is not yet validate-and-reuse: `MoveItEdgeAdapter.build_edge(candidate=...)` still invokes `_plan_joint` or `_plan_cartesian`; historical Cartesian waypoints can be hints, but an existing joint trajectory is not directly revalidated and returned. Saving files alone will not realize a trajectory-cache latency benefit.

## Discussion recommendations

- First compare atlas sampling and consumer semantics, retain branch provenance/connectivity and measure exact-target refine yield, payload-valid anchor yield, and complete-route yield. Prioritize boundary/portal/queried target coverage over uniform grid densification; do not promise benefit from rebuilding the same unloaded atlas.
- Connect structural batch generation and route-failure continuation through the actual typed entrypoint before attributing live savings to it. Preserve lazy fallback and shared request deadlines; avoid a strict intersection that drops unknown atlas space.
- Persist successful certified route segments as separate bounded experience, then attempt validation/reconnection under current robot/scene/attachment/load state before replanning. Account for actual grasp transform and newly placed obstacles, including unloaded return. Keep current request cleanup.
- Reconcile slot retention, atlas filtering, and route reordering so useful branch/path diversity survives Top-K. Slots passing endpoint priors still need carrying and return connectivity.
- Existing stage timing aggregates search as a residual. A later replay should separate candidate/index work, atlas refinement, scene preparation, endpoint checks, edge planning, certification, cache lookup/revalidation, and fallback. Report time to first complete certified trajectory plus timeout frequency; no measured speedup is asserted here.
- This is a review, not a dispatch-ready implementation plan or a new performance gate.

## Pointers

- `docs/status/evidence/moveit_atlas_route_review/2026-11-11_0943/inspection.json`
- `src/luggage_packing/scripts/placement_planner_node.py`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_packing/luggage_packing/placement_search_session.py`
- `src/luggage_packing/luggage_packing/placement_structural_candidates.py`
- `src/luggage_planning/scripts/reachability_atlas_builder.py`
- `src/luggage_planning/luggage_planning/atlas_prior.py`
- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/route_producer_factory.py`
- `src/luggage_planning/luggage_planning/reachable_graph.py`
- `src/luggage_planning/luggage_planning/grid_path_search.py`
- `src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
- `src/luggage_planning/luggage_planning/placement_prior_requests.py`
- `docs/architecture/placement.md`
- `docs/architecture/placement_prior.md`
- `docs/plans/PLACEMENT_STRUCTURAL_SEARCH_G3_20261024.md`
- `docs/agents/discuss/2026-10-31_2311_placement-regions-merge-grok-g1.md`
