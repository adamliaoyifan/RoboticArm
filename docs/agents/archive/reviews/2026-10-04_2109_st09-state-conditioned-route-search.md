# 2026-10-04 -- State-conditioned route search review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design recommendation in response to the user's robustness question; not a
dispatched implementation or a measured performance claim. Inspected satellite
HEAD `2bc6d970354683b63b00221851afa170d7a94c8b`. No planner code changed or sim run.

The existing planner already propagates actual Cartesian edge endpoints in
`grid_path_search._chain_from`. However, route construction supplies one
`slot_upper` joint seed (the last region node) to a target-only goal-seed
callback. Goal generation is therefore not conditioned on each search
frontier. The Run02 evidence supplied by the user is consistent with this
structural mismatch; this review did not replay that evidence.

Recommend strengthening the existing planner around online transitions from
the actual frontier state. Generate constrained local insertion/descent
continuations from that state; retain alternate upstream branches through
backtracking when continuation fails. Use free-space global planning for
transit where the motion contract permits it. A heading alternative must
preserve the frozen attachment transform and payload geometry, not merely
TCP position or a rectangular footprint.

Atlas samples should accelerate ranking and seeding. Sampling or IK failure
alone is not proof of continuous-space unreachability. Any change to existing
hard atlas rejection requires explicit revision of the normative placement
contract. Share the request budget across candidate expansions with bounded
local work and resumable alternatives; numerical quotas need offline timing
measurements before specification.

Keep existing typed routes, collision certification and execution checks.
Scope the work within target/edge generation and search scheduling rather
than creating a new orchestration framework. Failed bounded search must be
distinguished from proven infeasibility.

Before dispatch, define an offline matrix spanning payload sizes, measured
attachment offsets, start joints, occupancy, headings, reach boundaries and
atlas enabled/absent modes. Include known feasible control routes and known
invalid routes, held-out cases, per-case planning time, edge attempts,
continuity/collision outcomes and budget coverage. Establish target success
rate, repetitions and confidence rule from an explicit operational requirement;
one G3 success cannot substantiate robustness. The current main-workspace
placement architecture still describes whole-file atlas hash admission, so
reconcile it with the candidate's reachability identity before dispatch.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/grid_path_search.py`
- `docs/architecture/placement.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run02_20261004/`
