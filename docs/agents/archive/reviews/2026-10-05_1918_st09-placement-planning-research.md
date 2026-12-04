# 2026-10-05 -- ST09 placement planning research

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Research found that the closest established solution to ST09's unstable IK
branch selection is a Descartes-style layered graph: enumerate multiple IK
solutions at every constrained Cartesian waypoint, connect only collision-free
and branch-continuous transitions, then select one complete path globally.
MoveIt Task Constructor is a good reference for candidate/stage/fallback
orchestration, but adopting it does not by itself solve IK branch continuity.
The recommended bounded change is to retain the existing atlas as a weak
candidate prior, add a local layered IK graph only for the constrained
portal/insert/descend/retreat corridor, and leave free-space transit to MoveIt.

## Acceptance

- A selected slot has one collision-checked, branch-continuous solution across
  entry, descend, reverse retreat, and return boundaries before execution.
- Atlas status ranks candidates but cannot certify a complete route.
- Candidate failure yields to another candidate within a bounded per-candidate
  budget.
- The same fixed request and deterministic IK set select the same branch path.

## Risks

- A full migration to Tesseract or MoveIt Task Constructor is larger than the
  current ST09 need and would require new scene, execution, and certification
  integration.
- Pilz LIN/PTP gives deterministic segment semantics but rejects colliding
  paths rather than searching around obstacles, so it is not a replacement for
  candidate search.
- MoveIt Hybrid Planning addresses execution-time replanning; it does not solve
  offline placement-candidate or IK-branch selection.

## Pointers

- `docs/status/evidence/frame_migration/ST09-parallel-I-s6-readiness/5db68f4/`
- `src/luggage_planning/luggage_planning/grid_path_search.py`
- `src/luggage_planning/luggage_planning/route_producer.py`
- https://moveit.picknik.ai/main/doc/concepts/moveit_task_constructor/moveit_task_constructor.html
- https://github.com/tesseract-robotics/tesseract_planning
- https://github.com/tesseract-robotics/trajopt
- https://github.com/ros-industrial-consortium/descartes
- https://moveit.github.io/moveit_tutorials/doc/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html
