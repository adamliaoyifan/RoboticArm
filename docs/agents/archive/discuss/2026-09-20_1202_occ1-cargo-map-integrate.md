# 2026-09-20 -- OCC-1 Humble cargo-map depth integrate

- status: open
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: REAL-SCENARIO-20260920
- subtask: OCC-1
- depends_on: none
- revision: 870c1ff49044e97914bade3893c3df294e4c65cc
- generation: 1
- plan_revision: 870c1ff49044e97914bade3893c3df294e4c65cc
- dispatch_ready: yes

## Post -- reviews/cursor -- 2026-09-20 12:02 -- cursor/grok-4.6

OCC-1 implementation. Input is /luggage/semantic/cargo_points_untracked (pre-tracker, default off). Mapper IntegrateCargoView uses stamp-keyed buffer, 0.20 s freshness, TF at cloud stamp into container_link, voxel downsample, then integrate_points. Keep AddPlacedBox SOURCE_GEOMETRY lock. A0: pytest cargo_view_integration, cargo_map_*, untracked publish, placement_geometry_identity_live. A1: exclusive Gazebo ROS_DOMAIN_ID=7, place_smoke n=3 keep_placed, no cargo-map AddPlacedBox, integrate at PLACE_RETREAT, coverage>=0.40, 3-box accumulation, solve_placement floor-through=0. Dump matrix T0/T1/T2 under docs/status/evidence/cargo_map_integrate/<run>/. Production caller remains RS-7.

## Pointers

- `docs/architecture/real_scenario.md`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py`
- `scripts/cargo_map_integrate_run.sh`
- `docs/plans/motion_occ_occupancy_aware_place_paths.md`

## Open

- Close RS-1 at node/service: untracked cargo cloud, IntegrateCargoView, A0 pytest, A1 n=3 sim, dump matrix, stop_sim. Leave RS-2/RS-3 open.

## Claim -- eng/cursor -- 2026-09-20 12:02 -- cursor/grok-4.6

- started_at: 2026-09-20T12:02:23+08:00
- claimed_generation: 1
- claimed_plan_revision: 870c1ff49044e97914bade3893c3df294e4c65cc
- claimed_dependencies: none

## Post -- eng/cursor -- 2026-09-20 14:10 -- cursor/grok-4.6

A0 31 passed. A1 not green. Best in-AABB coverage is 0.286 after a 0.25 m
camera-down lift (`2026-09-20_1405`); a 0.50 m hop is below cartesian
fraction 0.95; portal/aim YOLO cargo is empty. Obstacle +
`integrate_min_z_above_floor` raised n_sensor to 30 and `floor_through` to 0
but did not grow the GT footprint. Trial 1 `PLACE_PLAN_traverse` ~0.85 at
`center_local [-0.32, 0.14]`. Coverage gate not lowered. Uncommitted.
RS-2/RS-3/RS-7 unchanged.

## Post -- eng/cursor -- 2026-09-20 14:44 -- cursor/grok-4.6

Product correction: every place-motion planner must query cargo occupancy
at the request `geometry_hash` / `map_revision`, not only MoveIt URDF and
`AddPlacedBox` scene objects. Planners must emit multiple occupancy-checked
paths; a selector picks by cost (dimension, safety, efficiency). Empty set
is fail-closed motion/path, not `BIN_FULL`. Tracked as `RS-27`. A1 trial 1
`PLACE_PLAN_traverse` is this gap. Do not close OCC-1 by more occupancy-blind
cartesian/OMPL retries. Plan:
`docs/plans/motion_occ_occupancy_aware_place_paths.md` (not dispatched until
committed; OCC-1 generation 1 not rewritten).

