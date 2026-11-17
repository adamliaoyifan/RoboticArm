# 2026-11-13 -- Remove exited root NBV modules

- role: eng
- agent: cursor
- model: composer
- cli: cursor
- status: done

## Summary

Deleted root `luggage_planning` NBV / smart-explore / active-view modules
that have no production importer. Kept view geometry, aim helpers, interior
camera intrinsics, downward tilt, and exploration contracts because the
joint-operation and vacuum paths still import them.

## Removed

- `cargo_nbv_planner.py`, `constrained_view_planner.py`,
  `interior_probe_planner.py`, `smart_explore_termination.py`,
  `active_view_recovery.py`
- Their exclusive tests, `distill_active_view_fixture.py`,
  `active_view_recovery.yaml.example`, and the active-view fixture JSON

## Kept

- `geometry_view_generator.py` (`post_place_explore`, `motion_planner_node`)
- `interior_view_scorer.py` (`CameraIntrinsics`)
- `container_aim_utils.py` (`release_coverage`, Gazebo view drivers)
- `downward_constraint_utils.py` (`vacuum_gate`)
- `exploration_contracts.py` (`test_sim_r1_contracts`)

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-11-13_1122_remove-exited-nbv.md`
