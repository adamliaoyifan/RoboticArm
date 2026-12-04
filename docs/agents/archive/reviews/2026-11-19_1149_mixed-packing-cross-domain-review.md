# 2026-11-19 -- Mixed packing cross-domain root-cause review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion/research only against HEAD163db8e8 and current source. No product edits,
new simulation, safety threshold change or dispatch. User supplied GLM-5.3's
counterfactual/interval-analysis summary; several table cells are truncated. Its
specific grid counts,14/295 unreconstructed cases and three-validator agreement
were not independently replayed in this review. Existing GEN8 timing/branch
evidence remains the independently established baseline.

The problem combines online irreversible spatial allocation, robust geometric
feasibility, task-and-motion planning and costly constraint evaluation under a
deadline. Main architectural hypothesis: nominal proposal ranking/retention does
not share the grasp-conditioned feasible domain used by final admission; rejection
does not sufficiently refine the remaining search. Expensive materialization and
uneven work scheduling amplify that mismatch. Occupancy percentage alone is not
usable free-space geometry or robot reachability.

## Evidence boundaries

- Static counterfactual floor feasibility does not establish IK, insertion,
  loaded-arm motion, retreat, observation or execution feasibility. Historical3/3
  execution cannot rule out motion limitations of unexecuted deep alternatives.
- About279s is measured bound-candidate time, roughly95% of the preparation
  response. That is not a measured95% avoidable-time fraction; original profile
  covers a subfunction with profiler overhead, not all historical branches.
- Envelope growth is an explicit uncertainty contract. Nominal GT fit is not
  authorization to reduce it. Representation overapproximation, duplicated margin
  and justified uncertainty must be audited separately.
- Containment is a useful necessary invariant for visualization; it cannot recover
  a unique general3D orientation. Frame transforms, actual hull/volume identity and
  geometry digest must be explicit. `scripts/figure_geom.py` uses nominal constants
  and correctly discloses observed-hull differences; it is not the production oracle.
- Zero feasible samples only proves a finite-domain result. A continuous interval
  exclusion proof can be stronger, but still depends on fixed grasp/orientation,
  hull/occupancy/phase assumptions. Three implementations sharing these assumptions
  do not eliminate model error. Union over allowed grasps is needed to claim all
  grasp alternatives excluded.

## Recommended architecture

1. Split pure measured grasp/envelope/waypoint binding from phase scene construction.
   Apply the same production release-hull,known-free-volume and settled-support
   predicates before materialization. Keep full scene isolation and certification.
   First establish semantic parity on identical recorded inputs, including explicit
   unsupported/missing-data outcomes. Do not implement an approximate rectangle test
   as an interchangeable replacement for the observed3D hull contract.
2. Generate/refine placement proposals on the actual grasp-conditioned feasible
   boundary. For fixed envelope and rotation, intersect eroded hull with complement
   of inflated occupied/forbidden regions and valid support. For convex hull faces,
   support-function inequalities calculate a placement frontier directly, including
   envelope offset/rotation and release height. Avoid fixed0.42–0.54 coordinates or
   fixed5cm retreats. Preserve native map origin/grid validation; boundary proposals
   augment rather than silently replace the retained finite-domain coverage.
3. Use extreme-point/free-space-boundary proposals, then same-domain coverage
   continuation. Keep floor/depth-region/compactness lexicographic policy; depth-region
   width remains max horizontal projection of the current measured box, common to
   all candidates in a decision. Within a region compare fragmentation and boundary
   contact; current-box feasible-space connectivity is a heuristic, not a future-box
   or robot-path guarantee. No future dimensions/catalog/sequence inputs.
4. Learn scoped constraints from proofs: hull violation excludes a region for the
   exact bound envelope; occupancy excludes its current placement region; one failed
   IK branch or path timeout excludes neither all grasps nor the whole placement.
   Maintain pending/search-incomplete states and budgeted continuation.
5. Schedule bounded work units, not only yielded successful candidates. Current
   `interleave_candidate_streams` calls next(stream); its producer can perform multiple
   contact rounds and rejected bound candidates before yielding. This establishes a
   scheduling mechanism concern, not measured starvation shares. Preserve resumable
   cursors and request-global deadlines; measure per-region opportunity and repeated
   work. Cost ordering must not silently replace density-first priorities.
6. For contact proposals, separate reusable observed-domain/footprint admissibility
   from target-specific desired UV ordering. Current `_propose_contact` rebuilds UV
   centres and calls containment for each target. Profile unique versus repeated
   domain/model/yaw/centre keys. Cache exact immutable results; bitsets/morphological
   erosion/prefix sums are candidates where predicates admit equivalent batching.
   Plane tilt, holes, masks, uncertainty and continuous yaw remain part of the key
   and predicate. No unproven angle quantization or new perception evidence.

Minimal functional interfaces are geometry/admission, candidate-domain cursor and
budgeted search; native motion certification stays the existing consumer. These are
adaptations of mature ideas, not a recommendation to introduce PDDL or a new generic
optimization framework into production.

## Proposed discriminating experiments

This is an experiment design for review, not a dispatch-ready acceptance plan.

- Archived replay: recover transforms/observed hull for previously unexplained
  cases first. Exact old/new admission equivalence on reconstructible cases; report
  missing inputs instead of guessing. Record avoided scene calls and wall/CPU cost.
- Placement opportunity: show the computed inner frontier and next-deep region are
  actually searched before centre fallback, with original region policy and same
  budget. Trace all positions/grasps/branches separately.
- Native geometric counterfactual: frozen original measured scene,grasp,start joints
  and uncertainty; test proposed deep endpoints through complete production planning
  and certification. A failure distinguishes geometric fit from motion feasibility.
- Layout effect: after a certified alternate first placement, execute and reobserve
  the changed world; only that measured new map may drive the next decision. Offline
  GT shifts remain diagnostics and cannot populate production occupancy.
- Factorial ablation: baseline, early admission only, feasible-boundary scheduling
  only, both; then isolate contact-cache/batch optimization for empty-large. Paired
  fixed workloads and equal budgets; treat any frozen-box reuse as an evaluation
  fixture, not planner knowledge. Report finite results, not success-rate improvement.
- Metrics: completed prefix, layer/depth coverage, certified-first-plan latency,
  failed-branch CPU, scene materializations, unique/repeated contact checks, native
  solve/certification and unassigned time, observed remaining-space geometry. Retain
  current capture/rehearsal/freeze gates. No new latency or density bar assumed here.

## Cross-domain sources

- LaValle, configuration-space obstacles: https://lavalle.pl/planning/node161.html
  (fixed-rotation translational geometry; not full arm reachability).
- Hellerstein/Stonebraker, Predicate Migration, SIGMOD1993:
  https://sigmodrecord.org/1993/06/03/predicate-migration-optimizing-queries-with-expensive-predicates/
  (cost/selectivity/dependency-aware evaluation order).
- Bohlin/Kavraki, Lazy PRM, ICRA2000:
  https://kavrakilab.rice.edu/publications/bohlin-kavraki2000path-planning-using.html
  (defer expensive checks, validate the final path).
- Crainic/Perboli/Tadei, Extreme Point-Based Heuristics:
  https://www.cirrelt.ca/documentstravail/cirrelt-2007-41.pdf
  (candidate placement representation matters; no robot/uncertainty completeness).
- Garrett/Lozano-Perez/Kaelbling, PDDLStream, ICAPS2020:
  https://arxiv.org/abs/1802.08705
  (conditional parameter generation and adaptive exploration/refinement).
- Bertsimas/Sim, The Price of Robustness,2004:
  https://www.mit.edu/~dbertsim/papers/Robust%20Optimization/The%20price%20of%20Robustness.pdf
  (uncertainty-set tradeoffs; its linear model is not a drop-in robot solution).
- Wilson et al., Dynamic Storage Allocation survey,1995:
  https://www.cs.hmc.edu/~oneill/gc-library/Wilson-Alloc-Survey-1995.pdf
  (external fragmentation analogy; boxes also require a physical insertion path).
- OMPL planner continuation interface:
  https://ompl.kavrakilab.org/core/newPlanner.html
  (continuation capability requires preserved problem/state; current RPC reuse is
  not established by the library API).

## Pointers

- `docs/status/evidence/final_qualification/20261119/FINAL_REPORT.md`
- `docs/status/evidence/final_qualification/20261119/root_g8_analysis/integration.json`
- `docs/architecture/placement.md`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_batches.py`
- `src/luggage_planning/luggage_planning/joint_operation/candidates.py`
- `src/luggage_planning/luggage_planning/joint_operation/scenes.py`
- `scripts/figure_geom.py`
- `docs/agents/reviews/2026-10-06_2329_st09-placement-funnel-discussion.md`
