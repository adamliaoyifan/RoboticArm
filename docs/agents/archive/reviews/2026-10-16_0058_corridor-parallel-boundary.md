# 2026-10-16 -- Corridor parallel-work boundary

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Bounded Cartesian corridor development can proceed independently of the
baseline diagnostics described in the latest user report. This decision does
not authorize a new live run or reopen the closed campaign.

## Boundaries

- Corridor work owns the opt-in planner class, focused tests and offline
  comparisons in its independent worktree and installation. Legacy Cartesian
  remains the default. Do not change endpoints, occupancy, ACM, safety gates,
  controller settings or execution timeouts to obtain a pass.
- Baseline work retains timing reconciliation, req-2a/2b scene comparison and
  traverse RTF investigation. These are separate from demonstrating that a
  relaxed Cartesian path recovers a genuine straight-path failure.
- Coordinate edits at the shared edge adapter and route-producer boundaries;
  do not merge simultaneous changes to those interfaces without review.
- Share immutable captured requests, scenes, model identity and diagnostics,
  not mutable live scenes or install trees. Missing exact Cartesian failure
  captures are a fixture dependency, not permission to fabricate inputs.
- Pure tests and capture analysis may run concurrently. Performance runs must
  use a declared resource profile and not contend with another agent's full
  stack. Serialize isolated MoveIt measurements with live workloads unless
  resource isolation has been explicitly established.
- Integrate only after the corridor's offline gates and baseline correctness
  repairs have been reviewed together. Online verification requires separate
  authorization. Corridor success cannot close the release-pose or handoff
  time-base failures and does not establish overall planning speedup.

## Pointers

- docs/plans/bounded_cartesian_corridor_experiment.md
- docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md
- docs/status/evidence/placement_search_efficiency/campaign_01/verdict.md
