# 2026-11-28 -- Robot-aware online packing model and optimization direction

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User asks for a systematic model of online ULD loading coupled to grasp choice,
arm operational range, uncertainty, stacking and motion search. This is a design
discussion, not a new runnable generation, budget, safety policy or implementation.
Keep the objective: measured closed-loop completed loading under current-item-only
information; report count/volume/time separately. No future-box distribution is
available, so global optimality or expected future capacity is not established.

The current bridge is partial rather than absent: contact proposals depend on
placement hints, exact attachment geometry is bound, Atlas supplies refined seeds,
native local paths and full-chain certification check actual candidates. The gap
is a reusable, explicit compatibility relation across placement, observed grasp,
configuration branches and aperture connections. A single XYZ reachability mask
cannot supply that relation.

## Proposed model

State: measured current box and legal contact domain, observed O/unknown state,
authoritative hull/support, retained static cargo bounds, robot/tool identity and
current joints, shared remaining computation budget. Placement P is settled box
pose; phase-specific release transform is derived by existing release policy.
G is box-from-TCP from an actually measured/qualified grasp. For fixed rigid grasp,
world-from-TCP at release equals world-from-release-box composed with G; pickup
uses its own measured world-from-box composed with the same G. They are not
independent choices. Post-release retreat uses an unloaded collision state.

Decision variables: (P, G, pickup branch, placement branch, aperture route,
phase trajectories). Feasibility requires legal support/hull/occupancy, qualified
pickup, loaded local placement and release, a connection from the actual pickup
branch, and unloaded retreat. Endpoint IK existence is necessary but insufficient.
Timeout or empty finite Atlas samples are unresolved search, not impossibility.

For each G, a TCP-pose reachability atlas can propose object placements through
the inverse grasp transform. It remains a sampled proposal/seed source. Exact
target refinement and current full-arm/payload collision checks must validate it.
Candidate production should interleave packing-driven EP/EMS/edge candidates and
manipulation-driven proposals, projected onto legal support and hull geometry.
Keep fallback exploration of unsampled regions under a bounded global budget.

## Responsibilities and interfaces

1. Evidence/geometry owner: explicit nominal, loaded and retained static bounds;
   no automatic shrink without spatial qualification. No parallel writable map.
2. Packing proposals: spatial opportunity and residual shape, with current-item
   dimensions only; they do not claim robot feasibility.
3. Manipulation compatibility: jointly bind P/G, phase tool poses and diverse joint
   witnesses; report per-stage proof/hint/unknown, cause, provenance and cost.
4. Motion certification: reuse existing native IK/local/connection/whole-chain
   services, preserving attachment/release barriers and current admission.
5. Search scheduler: lazy queues/retained cursors across depths, sides, headings,
   grasp and joint branches; no unbounded Cartesian product and no lost pending
   floor work when another phase spends the remaining time on geometry rejection.
6. Execute/adopt: current validation, real observations and next-snapshot identity;
   no predicted free occupancy or circular self-qualification.

Initially use a small internal record beside joint_operation's candidate owners;
do not add a ROS service, duplicate state owner or general PDDL interpreter.
The packing layer should consume a narrow callback/record rather than import
planning internals. Current evidence/admission schemas should be reused where
their meanings already fit; document exact phase and coordinate identities.

## Search and reuse

Cheap exact geometric proof should precede full scene materialization wherever
the consumer can reconstruct identical semantics from immutable geometry. Existing
prefilter before IK still follows expensive Python materialization in the frozen
run; scene-copy repair is a first measured step, not a complete fix.

Maintain a sparse graph of observed grasp identities, candidate placements and
configuration witnesses. Expand local paths/connection edges only when promising
and needed. Optionally develop reusable aperture/transport roadmap seeds for the
fixed cell, checking payload and changed obstacles online. A successful endpoint
does not certify an edge; empty roadmap search is not physical infeasibility.

Cache immutable geometry and exact certified witnesses with their dependencies.
Retain multiple IK branches; the archived equal-input calls produce materially
different successful joints. A stored successful witness is not the only solution,
and a timeout is never a reusable negative certificate. Cross-scene path reuse
requires current validation; exact matching is the conservative initial rule.

Current box volume is constant across its placements and cannot distinguish
those actions. Use remaining rectangle width/depth, opening access, fragmentation
and compactness as future-option surrogates. Robot accessibility of remaining
space is an estimate, not a promise for unknown future dimensions. Keep packing
quality and search cost distinct; choose among certified layouts while allocating
bounded work to diverse high-value candidates. No new arbitrary probability or
millisecond threshold is established in this review.

## Evidence-led implementation sequence

1. Freeze an offline corpus of completed and failed original3/mixed requests,
   exact scenes, current boxes/grasps, branches and budgets. Add a factor-level
   ledger so misses distinguish generation, binding, static proof, local IK,
   aperture connection, certification and unattempted work.
2. Introduce the compatibility record and bidirectional sampling using existing
   Atlas/contact/EP/EMS modules; compare against baseline on the same inputs.
3. Fix resumable opportunity allocation and move identical cheap checks earlier;
   validate configuration diversity and dependency-qualified reuse independently.
4. Compare remaining-space width/depth-aware ranking using only candidates with
   the same certification standard; do not conflate this with margin reduction.
5. Freeze a new integrated version only after meaningful positive/negative
   controls and legal motion witnesses; run the existing closed-loop ladder.

Metrics: known-positive false rejection count (must be zero in the declared
corpus, not proof over all continuous space), compatible-grasp and joint-branch
coverage, calls and host time to first certificate, construction/check/connection
time unions, duplicate-work identities, no-progress tails, unknown/timeout counts,
unused opportunities at stop, completed count/volume, layout gaps and per-box
cycle components. Missing witnesses remain not_evaluated. Separate per-module
offline ablation from combined live acceptance; no causal attribution from one
multi-change seed outcome. Repetition/seed/aggregation and numeric performance
targets must be declared in the later execution plan, not improvised here.

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/candidates.py`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/atlas.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed2_terminal/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_search_continuation_review/REPORT.md`
- FFRob: https://arxiv.org/abs/1608.01335
- PDDLStream: https://arxiv.org/abs/1802.08705
- Wang and Hauser, robot-packable constraints (offline problem; not an online
  optimality guarantee): https://motion.cs.illinois.edu/papers/ICRA2019-Wang-BinPacking.pdf
- Reuleaux reachability tooling: https://github.com/ros-industrial-attic/reuleaux
