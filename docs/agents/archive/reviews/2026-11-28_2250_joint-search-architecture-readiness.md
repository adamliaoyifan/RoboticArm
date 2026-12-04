# 2026-11-28 -- Architecture readiness for joint packing and manipulation search

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source review answering whether current architecture can support joint
placement/grasp/motion search. Yes for a staged internal search redesign; it is
not already a persistent cross-candidate joint search engine. No product edits,
performance experiment or new acceptance claim accompanies this assessment.

## Source-established findings

- `preparation.py` back-projects placement-side tool hints into measured contact
  proposals; bound geometry drives frontier and compact placement proposals.
  The system already couples grasp and placement, rather than being a strictly
  independent placement-then-pick pipeline.
- `candidate_geometry.py` separates lightweight bound geometry/admission from
  `materialize_candidate`; `OperationCandidate` in `planner.py` requires complete
  phase snapshots. This is a useful certification boundary but too heavy as the
  representation of every partial search node.
- `JointOperationPlanner` injects endpoint, connection and certification ports.
  It explicitly combines distinct pick/place local branch sets, retains complete
  certified plans and supports successful-path recertification. These are reusable
  boundaries; no reason to replace controller or perception ownership.
- Planner lines 276 onward consume one candidate at a time; local evidence and
  alignment memoization are scoped inside that iteration. The examined loop does
  not retain a global set of partial branch/edge results across competing targets.
  Existing contact/frontier cursors and successful-path caches must be reused,
  not inaccurately described as absent.
- `SearchSchedule` owns regions/layers/resource limits and candidate slices,
  while planner owns branch traversal and connections. A general joint scheduler
  cannot be added as another independent deadline/quotas layer on top.
- `scenes.py` currently reuses decoded static obstacle objects while serializing
  phase snapshots. Pick/carry/placed still differ in payload ownership and allowed
  contact semantics; shared geometry must not collapse these phase differences.

## Recommended bounded redesign

Keep Prepare/Execute external contracts initially. Introduce a focused request-local
search-session owner inside preparation, with partial records for placement/grasp,
local configuration witnesses, route edges, provenance and unresolved work. Keep
geometric proposals and exact checkers separate; only assemble an OperationCandidate
when a check needs its concrete phase state. All complete plans still pass existing
timing, certification, issuance and execution revalidation.

Extract single-candidate expansion/connection steps from planner rather than
duplicate its certification logic or grow prepare_node/runtime_ports. Extend the
existing scheduler into the sole global work allocator; preserve hard cancellation,
backend in-flight ownership and certification reserve. Separate layout preference
from computational expansion priority; timeout is unresolved, not an impossibility
certificate. Local failure must carry its scope before pruning related candidates.

Start with exact request-local reuse keyed by scene/phase, grasp/payload, joints,
constraints and model identity. Cross-revision incremental reuse needs separately
verified dependency/invalidation semantics and is not part of the first step.
Partial candidates may be interleaved without parallel native calls. A true B4P
multi-root forest sharing samples/trees would additionally need native planner
state/API changes; wrapping the current point-to-point port is not equivalent.

## Validation boundary

First extract interfaces with old order and budgets preserved; compare replay
admission outcomes and final certifier inputs. Then compare old scheduling against
joint partial expansion on the same frozen corpus, safety policy and compute
budget. Measure complete witnesses, expensive calls, scene assembly, timeout
censoring and memory. Exercise cancellation, map changes, branch-local failure,
wrong reuse and certification refusal. Live density/capacity improvements remain
unproven until complete closed-loop sequence experiments.

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `src/luggage_planning/luggage_planning/joint_operation/candidate_geometry.py`
- `src/luggage_planning/luggage_planning/joint_operation/scenes.py`
- `src/luggage_planning/README.md`
- `docs/agents/reviews/2026-11-28_2238_robot-packing-related-work.md`
