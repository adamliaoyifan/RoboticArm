# 2026-11-28 -- Joint search representation, reuse and scheduling design

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Concrete design supplement requested by user. A request-local search session owns
immutable problem inputs, deduplicated partial results and a single work schedule.
No production implementation or measured speedup is claimed. External Prepare,
Execute, certification and observation ownership remain unchanged initially.

## Representation

Use a small set of typed records with references, not a generic graph database or
a full Cartesian product of placement x grasp x joints x route.

1. SearchContext: current measured box/acquisition, immutable map/hull/model/tool
   identities, actual start joints, permitted six-orientation subset, configured
   uncertainty/support/contact policy and one deadline/cancellation owner. Existing
   snapshots supply geometry; this is not a second writable map.
2. PlacementProposal: exact container-frame settled pose, orientation ID plus
   physical rotation, support identity, source tags (EP/EMS/robot/interior), layout
   features and proposal coverage identity. Source provenance is a set: identical
   proposals from two generators are one spatial candidate with two sources.
3. BoundAlternative: references placement and qualified measured grasp, immutable
   AttachmentGeometry, derived pickup/release/retreat tool poses, admission result
   and references to local branch/connection results. Do not store copied meshes
   or every path in each alternative. Existing BoundCandidateGeometry is reusable.
4. WorkResult: a typed result of admission, local path, connection or certification,
   with dependency key, producer request ID, exact scope, reason, timings and an
   immutable payload reference. Configuration witnesses retain named joint order,
   raw winding and the concrete phase. Distinct q branches are not merged by TCP
   location. A geometric connection is not a timed execution certificate.

Work items reference a result key, operation kind, dependency refs, covered region/
orientation and the relevant cursor or seed state. Result lifecycle is untried,
running, valid, rejected, incomplete or invalidated. A rejected result always names
its scope. Finite IK failure/timeout is not a proof about every IK solution. A
colliding path rejects that path; only a proved invalid fixed endpoint may prune
all incident edges to that configuration. A candidate-scoped hull proof must not
invalidate other grasps with different bound geometry.

## Sharing rules

First implementation shares only within one pinned request. For each operation,
define its key from every semantic input it actually consumes: robot/tool/hull and
scene identities, phase-specific collision/ACM/payload state, attachment/support
policy, target or ordered raw start/goal joints, and validator parameters. If the
current native operation consumes full phase scenes, keep those full dependencies;
do not drop them merely because a path appears distant from changed objects.

- Same measured grasp and identical pickup-check inputs may share pickup local
  branches across placements; destination-specific retreat cannot be shared merely
  because the grasp matches. The existing combined endpoint solve API initially
  permits exact whole-call reuse only. Factoring pickup/place calls needs a separate
  parity-qualified adapter/backend change before claiming this finer reuse.
- Same phase, ordered endpoints, geometry and constraints may share a validated
  geometric edge. Path reversal is not automatically certified.
- A mathematical result retains original request/provenance and is referenced by
  new alternatives. Never relabel a captured response as a newly executed RPC.
  Existing request-bound identity validation must still happen at ingestion; final
  certification binds the complete new draft.
- Similar placements/grasps or changed scenes may reuse hints/seeds, not validity.
  A changed map/attachment/start invalidates affected current proofs; first version
  restarts the relevant session and uses old paths only through recertification.
- Existing SuccessfulPathCache remains a separate durable proposal facility. It
  is explicitly not a certificate store and keeps its whole-chain revalidation.
- Preserve useful completed work after incomplete searches. Do not resubmit the
  same exhausted input/seed/budget without a recorded new search opportunity.
  Bounded new seeds or larger allocations can be scheduled without becoming hidden
  scored-run retries. Existing backend in-flight ownership remains authoritative.

Store heavy immutable results once. Cap session memory and queued work; retain
incumbent certificates and referenced paths. Evict only unneeded results; eviction
means uncomputed/recomputable, never geometrically infeasible. Emit bounded events
and unique result refs rather than repeating CDR blobs for every consumer.

## Single scheduling owner

Extend SearchSchedule rather than layer another policy above it. Keep local native
deadline enforcement, but the session grants allocations from one global remaining
budget and certification reserve. Split planner's current candidate loop into
callable stages without duplicating its timing/certification logic.

Maintain ready work in three categories: explore (new diverse proposals/bindings),
connect (complete promising partial chains), certify (fully assembled paths).
Dependencies determine readiness. Region/support/orientation fairness and queue age
prevent a fast-rejecting family monopolizing dispatch; finite budget still cannot
guarantee that every family is tried. Retain measured first-solution coverage and
explicit unattempted work. Priority is a deterministic declared ordering over
coverage obligation, stage, layout rank, incremental cost estimate and age/tie ID;
exact precedence/budget policy is an experimental choice to freeze before A/B,
not an unmeasured new constant in this note.

Before a certificate exists, balance exploration and finishing promising chains.
Afterward preserve the certified incumbent and spend the existing improvement
allowance on alternatives that may improve the declared layout policy. Do not
confuse estimated computational ease with final layout quality. Multiobjective
retention may preserve diversity, but final incumbent comparison must use one
declared deterministic policy. Under that policy incumbent quality cannot regress;
this is not monotonic future capacity or global optimality.

Native calls are blocking bounded units in the current interface. Yield between
calls; only actual resumable producers expose cursors. Retaining results is not
resuming an OMPL tree. Share a native tree only after adding and qualifying an
explicit native continuation handle. Initial implementation remains serial, avoids
parallel backend calls and preserves cancellation/late-response isolation.

Dispatch accounts for measured cold/warm scene setup and solver time. Avoid repeated
sub-minimum slices that accomplish no work; defer or stop with budget-incomplete
when remaining resources cannot support a useful check plus certification. Cost
estimates guide allocation but never enlarge the caller deadline or safety limits.
Charge one actual RPC once even if several alternatives use its result; distinguish
spatial positions, grasp bindings, local branches and checked connection paths.

## Worked dependency example

P1/G1 and P2/G1 share measured grasp G1; P3/G2 has another grasp. After exact input
qualification they may reference the same pickup result for G1. P1/G1 with pickup
branch Q1 and place branch R1 times out on carry: preserve its local branches and
mark that attempt incomplete. Scheduler may try Q2/R1 or P2/G1's R2 next. P2/G1
with a complete certified chain becomes the incumbent. Later a better P1 result
can replace it only after full certification. A sensor/map refresh prevents reuse
of old validity without the prescribed new checks.

## Code boundaries and rollout

- Reuse candidate_geometry/contracts for typed immutable data; add a focused
  search-state module only for partial records and dependency indexes.
- A request-local session owns records and ready work; preparation supplies current
  evidence and candidate generators. Do not grow prepare_node or runtime_ports.
- Existing search_schedule owns budgets/fairness. Planner exposes local expansion,
  connection and draft assembly; existing certifier/issuance/execution remain owners.
- First extraction preserves old order/budgets and proves parity. Next enable exact
  request-local reuse. Then evaluate alternative scheduling. Add native multi-root
  continuation or cross-map incremental invalidation only as separate later work.
- Skip and recovery remain execution/orchestration responsibilities. Search returns
  certified plan or scoped incomplete/refusal; it never advances the physical feeder.

## Verification required before rollout

Use installed consumer behavioural tests and frozen replay: duplicate proposals
preserve sources; identical calls execute once; changed payload/phase/ACM/start or
scene cannot hit a validity cache; multiple IK branches survive; timeout does not
erase local witnesses; colliding edge does not reject a whole placement; late RPC
cannot be adopted into a new session; invalidated certificates cannot execute;
incumbents survive failed improvement; terminal counters equal actual operations.
Identity-safe factoring must compare native inputs/results against the old path.

A/B freezes geometry/safety/inputs/resources and records first complete plan time,
all timeout counts, scene assembly, unique native calls, real cache savings, peak
memory, proposal coverage and certified layout. Sequential native baseline must
use the same safety oracle. Long-sequence executed count and hull utilization are
subsequent live outcomes; offline savings alone do not establish capacity benefit.

## Pointers

- `docs/agents/reviews/2026-11-28_2318_online-packing-agreed-requirements.md`
- `src/luggage_planning/luggage_planning/joint_operation/candidate_geometry.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `src/luggage_planning/luggage_planning/joint_operation/connection.py`
- `src/luggage_planning/luggage_planning/joint_operation/path_cache.py`
