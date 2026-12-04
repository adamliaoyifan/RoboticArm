# 2026-10-07 -- Request compare and portal replay

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The occupancy collision negative stands on its own: the production checker still rejects a penetrating state. Two Selects of the old request both certified request-list index 141. That pose is present in the new request at list index 7, field slot 57, and the online row refused it as `MAP_STALE_REPEATED` (age about 69.3 s). The 26 recorded online attempts spend 89.0 s on `LATTICE_NO_CHAIN` and 20.5 s on five `EDGE_BUILD_FAILED` rows. The four saved goal vectors are inside the Gazebo URDF position limits. Replaying those goals on a scene reconstructed from the saved request returned MoveIt code 1; the pre-call validity query reported only `elfin_base` / `robot_pedestal`. That reconstruction is not the online submission snapshot. `n=3` was not started.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_request_compare_20261007.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_portal_edge_replay_20261007/edges.json`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_new_request_select_20261007/summary.json`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/moveit_edge_adapter.py`
