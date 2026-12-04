# 2026-10-07 -- Confirmation is a token-bound transition in the mapper

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

## Summary

Review of the opt-in gate found that "integrated successfully" cleared the pending bit before coverage was checked, and that an integration already running could clear a newer placement. The pending state is now a list of change records with a monotonic token, the change time and the box footprint (`occupancy_confirmation.PendingConfirmation`). One integration clears a record only if it began after the record existed, its frame is strictly later than the change, the request was settled, and (for a placed box) a sensor cell lies in the footprint. The transition runs in the mapper inside the integration commit. The driver's `view_stop` is now only a stop rule and uses the same `footprint_sensor_hits`, moved into `luggage_perception`.

Also corrected: the producer no longer skips the entry gate for a revalidator without `policy`, and `_stage_timings` no longer defaults a missing `budget_ns`; the test fakes now carry both. The map acceptance rows run on their own (`test_st09_c_map_acceptance_rows_run_on_their_own`); my earlier note that the attachment failure hid them was wrong, because the map loop runs before it, but they are now independent anyway. `scripts/st09_i/check_install_matches_src.py` compares source and install hashes after a documented clean `colcon build`; it caught that my manual copy had missed the new module.

Scope claim: only the enabled path (`require_confirmed_map:=true`, two-box rehearsal profile) has the new contract. Default-off flows are unchanged, not repaired. Not run: online two-box rehearsal, n=3. Pre-existing failures: attachment expiry in `test_acceptance_evidence` and `test_trajectory_certifier`, and the atlas replay fixture test.

## Pointers

- `/tmp/elfin-st09-converge-i/src/luggage_perception/luggage_perception/occupancy_confirmation.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/test/test_occupancy_confirmation.py`
- `/tmp/elfin-st09-converge-i/src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `/tmp/elfin-st09-converge-i/scripts/st09_i/check_install_matches_src.py`
- `/tmp/elfin-st09-converge-i/docs/architecture/motion_generation_convergence.md`
