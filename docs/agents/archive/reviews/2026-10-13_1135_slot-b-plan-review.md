# 2026-10-13 -- Review of the yaw-180 slot B plan

- role: reviews
- agent: cursor
- model: claude-opus-5.5
- cli: cursor
- status: done

## Summary

The slot B plan is withdrawn as written. Master `b1de4cb` (merged
2026-10-13) removed the executor IK and pose-target fallback that the
failed run used, so the `_atlas_seed_provider` key fix has no caller.
The MoveIt scene already holds the container mesh, and the rejected
transits were in open air outside the door, so adding a container body
would not stop them. In the slot B traverse, the committed box A was in
neither the occupancy sweep (0 objects) nor MoveIt. First re-baseline on
master, then make placed boxes visible to planning.

## Risks

- The trajectory-optimization evidence proves that a path exists, not
  that it can be executed. Its orientation error is measured against
  slot A's goal. Its 11 mm box-A gap is near the roughly 8 mm attach
  offset. It checks only the payload, not the arm links.
- The 34-of-51 atlas count uses single-point, empty-load reachability.
  It is not a bound on how many boxes can be placed in order.

## Pointers

- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/failure_replay.md`
- `docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/outside_hull_attribution.json`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `src/luggage_planning/luggage_planning/seed_chain.py`
