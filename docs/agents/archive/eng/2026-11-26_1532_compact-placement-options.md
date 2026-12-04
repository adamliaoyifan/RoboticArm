# 2026-11-26 -- Compact placement optimization options

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requests optimization options for excessive inter-box spacing. This is a design review, not an implementation or a new scored run. Inspected development HEAD 9c0ff1ff and capacity results from product 5219d090. The inspected frontier/ranking/coverage/planner/schedule files have no committed differences between those revisions.

Current production already generates observed-obstacle boundary offsets using the bound release envelope and existing margins. FrontierRanking orders support/depth region before geometric compactness; certified solution comparison includes largest remaining rectangle, opening-connected area, fragmentation, immediate-cell contact, wall distance and layout expansion. Progressive coverage deliberately visits partition interiors. These are useful mechanisms, but immediate-cell contact is not a continuous inter-box distance metric, and bounding-box expansion cannot distinguish every internal gap. Existing packing/placement_snug_ranking.py also has an equal-top filter and legacy/offline envelope semantics; it should not be wired into mixed-height production wholesale.

Three-box success is established, but this review has not reconstructed actual settled face-to-face distances or shown that a closer alternative has a certified full motion. Excess spacing causing the later stop remains a hypothesis. Mixed-case stop mechanisms are native cap/local place failure or connection deadlines, not proof of geometric fullness.

Recommended incremental design:

1. Replay each archived decision with its own map, measured dimensions, attachment and frame transforms. Keep issued targets, measured settled geometry and evaluation-only physical references separate. Quantify face distance, projected side overlap, conservative clearance, and candidate fate. Trace required margins through existing consumers rather than adding or subtracting a fixed allowance.
2. Extend the existing frontier with face-aligned snug candidates and bounded local refinement around certified placements. Reuse measured neighbor boundaries and both horizontal orientations; preserve existing admission, release, support and unknown semantics. New poses require fresh full-motion certification; never slide an issued plan or physically push a placed box.
3. Rank same-layer/same-depth-region placements by remaining usable-space shape plus continuous excess side gap and shared-side extent. Unequal-height neighbors count where vertical intervals overlap. Keep structure geometry distinct from confirmed cargo where provenance permits; unknown never provides adjacency evidence. Measure largest free rectangle dimensions/aspect ratio and opening connectivity as heuristics, not future-size or arm-route guarantees.
4. Give compact and coverage candidates observable bounded search opportunities in the existing scheduler. Retain a certified incumbent during improvement. Do not assume a coarse operational range is full-arm reachability, or consume the whole budget retrying tight but unreachable targets. Avoid a new independent scheduler or duplicate ranking implementation.
5. Compare candidate generation, ranking and scheduling changes separately offline, then perform a newly frozen three-box and mixed-sequence comparison. Measure actual gaps, map/safety clearances, residual-space shape, certified alternatives, attempts, per-stage wall time, completed count and explicit stop reason. Capacity benefit requires actual sequence runs; same-snapshot replay alone cannot establish it.

Relevant references: Extreme Points for candidate generation (Crainic/Perboli/Tadei), empty maximal spaces for residual-space representation, and robot packing work that jointly checks stability and executable motion. Use placement concepts only; no offline sorting/future-size information is allowed online. Full optimality is not guaranteed for unknown irreversible arrival sequences.

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_coverage.py`
- `src/luggage_planning/luggage_planning/joint_operation/remaining_space.py`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `src/luggage_packing/luggage_packing/placement_snug_ranking.py`
- `docs/architecture/placement.md`
- `docs/status/evidence/capacity_closure/20261125/certreserve_generation/final/REPORT.md`
- https://www.cirrelt.ca/documentstravail/cirrelt-2007-41.pdf
- https://doi.org/10.1007/s00170-022-10601-9
- https://motion.cs.illinois.edu/papers/ICRA2019-Wang-BinPacking.pdf
