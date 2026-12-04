# 2026-10-02 -- ST09 placement selection audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Repaired the two historical ST09 role-note contracts and audited the current
placement-selection boundary. The next slot is selected from the current
versioned cargo surface map and placed-box inputs, then filtered by hull,
support, overlap, aperture, insertion corridor, and reachability before score
ranking. Carry motion has a separate occupancy and MoveIt collision gate.
The intended contract is present, but ST09 is not yet evidence-complete: the
current dirty candidate still has a known rectangular candidate-generation
versus exact-hull inconsistency, and `RS-27` remains open until the selected
path is proven to use the same current occupancy throughout execution.
The successor execution plan now makes transport yaw, IK joint family,
asynchronous map revalidation, and the single MoveIt 2 graph entry explicit.

## Pointers

- `docs/agents/eng/2026-10-01_2228_st09-dynamic-exit.md`
- `docs/agents/eng/2026-10-01_2245_st09-view-empty-frame.md`
- `docs/architecture/placement.md`
- `docs/architecture/container_geometry.md`
- `docs/plans/frame_migration_st09_planner_convergence.md`
- `/tmp/elfin-st09-g3/src/luggage_packing/luggage_packing/placement_solver.py`
- `/tmp/elfin-st09-g3/src/luggage_packing/scripts/placement_planner_node.py`
- `/tmp/elfin-st09-g3/src/luggage_planning/luggage_planning/trajectory_selector.py`
- `/tmp/elfin-st09-g3/src/luggage_planning/scripts/motion_planner_node.py`
