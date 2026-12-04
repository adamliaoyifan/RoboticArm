# 2026-10-23 -- Perception-to-planning status and safety-gate map

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Mapped the current worktree (`599c96a8`, dirty) from DetectLuggage through certified place execution: three nested machines (cycle orchestrator, suction retry, ST09 admission), the full reason-code taxonomy, and the confirmation messages that must pass before the arm may move to the next action. Latest uncommitted packing diffs only add wrist-heading ranking and seed-chain annotation; they do not add or rename reason codes.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/architecture/container_geometry.md`
- `docs/architecture/motion_generation_convergence.md`
- `src/luggage_planning/luggage_planning/orchestration_contracts.py`
- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/pick_authorization.py`
- `src/luggage_planning/luggage_planning/suction_retry_contracts.py`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `st09_contracts/reasons.py`
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
