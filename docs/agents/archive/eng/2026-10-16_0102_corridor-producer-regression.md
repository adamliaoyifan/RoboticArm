# 2026-10-16 -- Corridor producer regression

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Test-only commit 223d3a7a verifies the real producer's experiment budget hook
runs exactly once, before any edge, on a complete fake-backed route. The
producer and capture suites pass 62 tests. No external services were launched.

## Findings

- Initial inspection incorrectly suspected result JSON contained a ROS message.
  Following the actual runner retimer showed a TimedTrajectory dataclass.
  The proposed serialization change was removed before committing. Added a
  regression that serializes the actual result type with its full knot data.
- The budget lifecycle test uses production plan_place_route and deterministic
  collaborators; it proves lifecycle ordering, not native route feasibility.
- Exact historical Cartesian failure fixtures remain insufficient. The formal
  36-edge and conditional Select experiments remain not_evaluated. The goal
  is active; this increment is implementation verification, not acceptance.

## Pointers

- 223d3a7a
- docs/status/evidence/bounded_cartesian/g1/factory_budget01/producer_capture.xml
- docs/plans/bounded_cartesian_corridor_experiment.md
- docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md
