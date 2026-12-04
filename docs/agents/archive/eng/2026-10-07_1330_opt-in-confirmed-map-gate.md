# 2026-10-07 -- Opt-in pending bit for the cargo map

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

## Summary

The map-update rules are one pending bit. A release, removal, disturbance or container pose change sets it. Only an integrated sensor view clears it. A commit never writes a timestamp when the gate is on.

The gate is a mapper parameter, `require_confirmed_map`, default false. Off, a commit stamps the node clock as before and nothing is pending, so `place_only`, `pack`, `place_smoke` and the orchestrator are unchanged. The two-box rehearsal profile turns it on (`scripts/frame_migration_st09_rehearsal.py`, launch arg in `sim_world.launch.py`).

Deviation from the plan: the switch lives in the mapper, not in the route producer. The stamp and the pending bit are both written there, and a producer-side switch would still have refused flows whose commit left the stamp at 0. The producer refuses whatever the surface reports.

The planner and the driver share one reason, `MAP_CONFIRMATION_REQUIRED` (renamed from `MAP_OCCUPANCY_UNCONFIRMED`). `cargo_map_integrate_eval_driver` records `map_confirmation` per trial and stops with that fail code when aim and look-back leave no footprint hit. The integrator's own reason is kept as `view_reason`.

Verified offline: perception, `cargo_view_sequence`, ST09 C/D/I suites, 0 new failures. Not verified: no online two-box run, no n=3. Pre-existing failures that this change does not touch: `test_acceptance_evidence` and `test_trajectory_certifier` (attachment expiry), `test_complete_fixture_replays_atlas_on_and_off`. The acceptance-matrix failure stops that test before the map rows I edited, so those rows are not exercised by it.

Known limit: the mapper clears the bit on any successful integration. Whether the view covered the new box is the driver's `view_stop`. `GetCargoMapStats` has no confirmation field, so only the surface entry gate reads the bit.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/cargo_view_integration.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `/tmp/elfin-st09-converge-i/src/luggage_gazebo/luggage_gazebo/cargo_view_sequence.py`
- `/tmp/elfin-st09-converge-i/src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py`
- `/tmp/elfin-st09-converge-i/docs/architecture/motion_generation_convergence.md`
