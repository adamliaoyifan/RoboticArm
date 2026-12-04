# 2026-09-21 -- Occupancy for all segments + failure-time occ/cloud/depth capture

- role: eng
- agent: claude-code
- model: glm-5.3
- cli: claude-code
- status: open

## Summary

Two user-directed changes on the MOTION-OCC motion path: (1) cargo
occupancy injection widened from `transit`/`traverse` to every planning
segment, guarded by a landing-footprint exemption so insertion into its
own slot is not false-blocked; (2) plan/execute failures freeze the
occupancy snapshot plus the source cloud and depth frame. Offline gates
pass (642 tests, 28 new); sim verification pending the A1 hull blocker.

Thread: [2026-09-20_1538_motion-occ-place-paths](../discuss/2026-09-20_1538_motion-occ-place-paths.md).

## Changes

1. `occupancy_place_paths.py`: `exempt_footprint_locals` (in-hull
   waypoints anchor a payload+arm_radius+inflate exemption footprint),
   `occupancy_collision_boxes(..., exempt=)` and
   `sweep_polyline(..., exempt=)` skip exempt cells (hull containment
   untouched). Optional kwargs only — existing callers unchanged.
2. `motion_executor.py`: `set_occupancy(..., exempt_locals=)` threaded
   into `_occupancy_ok_points`; the boundary's `occupancy_boxes` are
   re-derived with the same exemption.
3. `motion_planner_node.py`: `occupancy_segments` param (default `*`,
   `transit,traverse` restores carry-only), `occupancy_exempt_margin_m`
   (sim A/B knob), exemption anchors from the segment's waypoints+target
   at the tool-down place yaw (`tool_down_yaw`); probe service wraps
   `_prepare_occupancy`/`_clear_occupancy` so probes see execution's
   occupancy; failure boundary records gain `occ` + `capture` blocks;
   `debug_capture` param gates two latest-cache subscriptions
   (`cargo_points_untracked` BEST_EFFORT, preprocessed depth RELIABLE).
4. `debug_capture.py` (new): binary-PLY/npy/sidecar writer, decimation
   ≤20k points, per-artifact best effort (`missing` reasons, never
   raises).
5. `place_smoke_driver.py` `_freeze_motion_replay`: copies
   `capture_*` artifacts into `replay/`, lists them in manifest
   artifacts, surfaces `capture_missing` in trial extras. Not in
   manifest `missing` this wave (no `replay_possible` flip until the
   capture proves stable in sim).

## Evidence

- Offline: 642 passed across luggage_planning + luggage_gazebo
  (baseline 614; new: exemption semantics incl. "lateral scrape outside
  the corridor still collides", debug_capture round-trip, scope
  predicate, replay copy).
- Sim: not run — A1 still blocked by the uncommitted hull regression
  (20/20 `outside_hull`, 20:45 thread reply). No simulation claim.

## Residual risk (deliberate)

The landing corridor (payload + arm_radius + inflate around the slot)
is cargo-sweep-blind during the segment aimed at that slot. A lateral
drift into an occupied neighbour inside the corridor is not caught by
the cargo sweep or the injected boxes for that segment; MoveIt URDF +
container STL (+ `AddPlacedBox` in committed flows) still protect, and
insert/descend require cartesian fraction 1.0 with no OMPL fallback.
First scored A1 with `occupancy_segments=*` must watch
`PLACE_PATH_INFEASIBLE occupancy blocked cartesian` rates on
insert/descend/retreat for false positives (then raise
`occupancy_exempt_margin_m`) and boundary `occupancy_checked` coverage.

## Follow-ups

- Sim A/B: `occupancy_segments:=transit,traverse` baseline vs `*`.
- Once failure capture is proven in sim, promote `capture_missing` into
  the manifest `missing` gate.
- `CARRY_SEGMENT_NAMES` in `place_path_planner.py` is documentary only;
  merge its meaning into the new scope param doc when touched next.

## Addendum -- 2026-09-21 21:50 -- review follow-ups + landing

- `apply_variant_to_segment(frame_convert=...)` is now the single
  waypoint-injection point (driver override replaced); production-chain
  selector integration recorded as the thread follow-up.
- `load_selector_weights`: src -> share resolution + stderr warning on
  fallback. Pre-existing same-class bug in
  `luggage_description/handeye_layer3.py` (and livox_d555 align test)
  left for its owner; PF-A1 static audit failure pre-existing on HEAD.
- Wave landed as thematic commits; install rebuilt (msgs `placed` field
  verified); per-package suites green except the two pre-existing areas.

## Pointers

- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
- `src/luggage_planning/luggage_planning/debug_capture.py`
