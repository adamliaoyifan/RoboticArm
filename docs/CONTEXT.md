# Elfin Humble Workspace Context

Last updated: 2026-12-08 (LiDAR occupancy default, measured OCC, shell collision).

This repository is a ROS 2 Humble colcon workspace for an Elfin S20 luggage
loading cell. The active production route is complete-operation planning and
execution on measured occupancy, not the 2026-09 YOLO closed-loop migration
path.

```text
operator START
  -> initialize one selected map owner (default O; explicit G alternative)
  -> integrate measured ULD map
  -> observe pickup box
  -> joint-operation prepare
       simulation profile: canonical search, builtin_1cm, top_fresh, EIT* V2
       hardware launch default: search_mode=legacy
  -> execute the certified plan
  -> release, then top_fresh return observation
```

`sim_world.launch.py` loads `joint_operation.profile.yaml` by default.
`planning_pipeline` must be `joint_operation`; `legacy_segments` is refused
before composition. The profile selects O/`observer`, LiDAR-only OCC
(`operation_o_sources=lidar`; RGB-D remains available for pickup sensing), `operation_search_mode=canonical`,
`operation_settled_geometry_policy_file=builtin_1cm`,
`operation_post_place_completion_policy=top_fresh`, and
`operation_connection_backend=eit_star` on the V2 connection service with graph
reuse disabled. CLI overrides the profile. An empty profile does not restore
segmented packing. Hardware packing still defaults its search-mode argument to
`legacy`; compare it with simulation only when that argument is set explicitly.
Exactly one map owner supplies measured evidence, and launch alone authorizes
no cycle. Occupied cells enter collision at their measured size
(`collision_margin_m` and `vertical_collision_margin_m` are 0). The planning
body is the safety envelope (`planar_padding_m` 0.01 on each local X/Y face).
Simulation suitcase collision is the visual shell with soft straps removed.
Production builds use `build/`, `install/` and `log/`; see
[workspace layout](architecture/workspace_layout.md).

Authoritative contracts:

| Need | Open |
|---|---|
| Architecture index | `docs/architecture/README.md` |
| Production cycle | `docs/architecture/production_orchestration.md` |
| Placement / map | `docs/architecture/placement.md`, `cargo_grid.md` |
| Workspace / connections | `docs/architecture/workspace_layout.md`, `connection_backends.md` |
| Agent mailbox | `docs/agents/discuss/OPEN.md` |
| Active plans | `docs/plans/README.md` |

Historical closed-loop, calibration, migration, OCC, loading, and
packing-search plans are under `docs/archive/plans/`. Completed agent threads
are under `docs/agents/archive/`. Neither is the current product route.

Recorded checkpoint (2026-11-13, not a current-revision acceptance claim):
continuous selected-pose admission, stationary
pre-pick geometry history, calibrated LiDAR structure-terminal support and
successful-path proposal persistence are implemented. One full-model RGB-D/O
floor/floor/stack execution passed functionally; sampled physical payload
containment failed for boxes 2/3. Hardware geometry accuracy, actual calibrated
LiDAR qualification and real-cell baseline are not established. See the
[implementation and evidence report](status/evidence/geometry_plan_reuse/20261113/REPORT.md).

The current whole-operation composition accepts `occupancy_backend=observer|grid_g`
and binds matching map readers during prepare and execution, without backend
fallback after failure. Implementation support is not G physical three-box or
mixed-sensor qualification; see the current
[orchestration contract](architecture/production_orchestration.md).
The [2026-11-13 G/O review](agents/archive/reviews/2026-11-13_1222_tolerant-geometry-go-review.md)
records the earlier interface state, not the current implementation inventory.
Simulation discrepancies alone do not authorize simulator-specific perception
tuning. Atlas/cache benefit claims likewise require the named evaluation and
its actual evidence, not implementation presence.

Package map, build commands, and launch details: see
`docs/architecture/README.md` and the package READMEs under `src/`. Do not
treat archived hardware YOLO dual-machine notes as the default startup path.
