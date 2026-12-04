# 2026-11-11 -- Upper-layer V1 design review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- completed_at: 2026-11-11T20:43:00+08:00

## Summary

Design review only, no implementation or simulator. The two-level candidates,
box-center frame, joint grasp selection and target-three/minimum-one policy are
sound foundations. Not implementation-ready: contact/support semantics and
moving-box trajectory certification need concrete contracts before API expansion.
Reviewed the unique worktree plan through G8; plan was not rewritten by this review.

## Findings

1. P1 -- COM support domain incorrectly conflates actual contact area with the
   region over which a rigid box can distribute support reactions. Plan lines
   292–296 require the COM to lie inside actual surface union with 20 mm margin,
   explicitly excluding the convex hull; lines 556–558 extend checks along the
   push. Thus crossing a 4 mm seam in the aligned fixture rejects a path whenever
   COM traverses the gap, even with >60% area on surrounding coplanar tops.
   Define separate contact-area geometry and stability support polygon under the
   explicit rigid/coplanar V1 assumptions. Keep holes excluded from area. Do not
   extrapolate this rule to arbitrary uneven/compliant luggage without modeling.

2. P1 -- Contact-complete transition lacks an executable geometric/observation
   predicate. Plan lines 297–301 require contact before release but provide no
   normal-gap/tolerance/evidence contract. cargo_grid.md specifies top-of-voxel
   heights that can overestimate by one cell (default 10 mm). Perfect occupancy
   classification therefore does not imply exact contact elevation. A nominal
   landing at the voxel face can leave a gap; release then violates the no-settle
   assumption. Specify separate contact surface geometry, error/gap bounds and
   transition observations; never infer physical contact from a completed joint
   trajectory or simulated GT in a live perception adapter.

3. P1 -- Moving-object state is absent from the concrete plan contract. Plan
   lines 550–565 include push direction/distance and timed robot stages, but no
   box-pose path synchronized to those stages or push model/domain. A frozen
   released-world obstacle either stays at the handoff location or gets hidden
   using collision allowance; neither checks swept cargo collisions. Add a
   geometric box pose as a function of push progress, synchronized tool contact
   and per-state scene composition, with explicit quasi-static assumptions and
   execution observations. Physics validation remains separate; do not implement
   this model by commanding the simulated object's pose.

4. P2 -- Whole-path minimum robot clearance can be a non-discriminating rank.
   Plan lines 654–671 exclude allowed contacts but leave contact approach and
   withdrawal phase limits unspecified. Every grasp/push approach tends to zero
   separation from its intended surface. Common fixed start geometry may also
   bound all plans by the same minimum. Specify contact-transition domains and
   separate non-contact collision score from intended contact gap; retain hard
   collision tests. Add a pair of actually distinct arm-clearance cases proving
   ranking changes the chosen solution rather than always falling through.

5. P2 -- Current first-stage input scope is not consolidated. Lines 343–355 and
   383 require actual camera-chain data while lines 533–536 allow ideal sim
   fixtures only as algorithm experiments. The user later explicitly authorized
   accurate simulated snapshots matching real interfaces. Freeze separate names
   and acceptance for ideal-input motion experiment versus measured-camera
   integration, so a first implementation neither blocks on unnecessary sensor
   work nor misreports ideal data as full perception validation. Keep provenance.

6. P2 -- The runnable acceptance contract remains intentionally incomplete.
   Lines 381–388, 503–505 and 642–645 leave budgets, geometric precision, lower
   cargo motion tolerances, final pose tolerance, repetitions and diversity
   thresholds open. API names/DTO versions do not resolve these. Add a minimal
   executable matrix and numeric configuration before dispatch; do not demand
   user product decisions for every routine implementation detail. Freeze known
   positive/reject cases and explicit not_evaluated rules, including new 60% area
   gates, not just historical G1 IK candidates.

## Recommendations

Retain immutable versioned inputs, but call the aggregate PlanningInputs and
use small pure functions/iterators internally. Keep one public planning entry
and the existing execution boundary; defer exposing public sessions/cursors/
tokens until a cross-process requirement warrants them. This is a simplification
recommendation, not evidence that the current explicit ownership is incorrect.

Before broad candidate/API implementation, verify the joint handoff interval
using actual geometry and the newly adopted area threshold: for a uniform
rectangular box with full-width coplanar support, insertion d must satisfy
max(0.60*L, 0.50*L+0.020) <= d <= tool-clearance/withdrawal upper bound.
For L=0.55 m the area threshold requires 0.330 m, versus the historical
COM-only lower bound 0.295 m. Historical candidate counts do not establish a
nonempty interval under the new requirements. This is a geometry prerequisite,
not authorization to change thresholds or redesign the tool.

The existing worktree vacuum backend explicitly uses kinematic follow while
attached. Document that model's limits for inversion/contact load evidence;
require follow disabled and released-body ownership confirmed before physical
push. Do not count a retained follow attachment as a successful push experiment.

## Pointers

- /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md
- /tmp/elfin_uld_upper_layer_g1/research/uld_upper_layer/geometry.py
- /tmp/elfin_uld_upper_layer_g1/research/uld_upper_layer/action.py
- /tmp/elfin_uld_upper_layer_g1/src/luggage_planning/luggage_planning/vacuum_backend.py
- docs/architecture/cargo_grid.md
- docs/architecture/placement_prior.md
- docs/architecture/production_orchestration.md
