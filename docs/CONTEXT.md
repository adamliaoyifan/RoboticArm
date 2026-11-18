# Elfin Humble Workspace Context

Last updated: 2026-11-18 (route orientation; dated evidence remains dated).

This repository is a ROS 2 Humble colcon workspace for an Elfin S20 luggage
loading cell. The active production route is complete-operation planning and
execution on measured occupancy, not the 2026-09 YOLO closed-loop migration
path.

```text
operator START
  -> initialize one selected map owner (default O; explicit G alternative)
  -> integrate measured ULD map
  -> observe pickup box
  -> shared PlacementQuery (directed headings)
  -> joint-operation prepare (atlas / aperture routing)
  -> execute certified joint plan
  -> release / verify / return observe
```

`sim_world.launch.py` loads `joint_operation.profile.yaml` by default: complete
operation, O/`observer`, RGB-D. CLI overrides profile, then built-in fallbacks;
an empty profile path retains the legacy segmented fallback. Exactly one map
owner supplies measured evidence, and launch alone authorizes no cycle.

Authoritative contracts:

| Need | Open |
|---|---|
| Architecture index | `docs/architecture/README.md` |
| Production cycle | `docs/architecture/production_orchestration.md` |
| Placement / map | `docs/architecture/placement.md`, `cargo_grid.md` |
| Agent mailbox | `docs/agents/discuss/OPEN.md` |
| Active plans | `docs/plans/README.md` |

Historical 2026-09 closed-loop / calibration / migration context is archived
under `docs/archive/` and is not the current product route.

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
The [2026-11-13 G/O review](agents/reviews/2026-11-13_1222_tolerant-geometry-go-review.md)
records the earlier interface state, not the current implementation inventory.
Simulation discrepancies alone do not authorize simulator-specific perception
tuning. Atlas/cache benefit claims likewise require the named evaluation and
its actual evidence, not implementation presence.

Package map, build commands, and launch details: see
`docs/architecture/README.md` and the package READMEs under `src/`. Do not
treat archived hardware YOLO dual-machine notes as the default startup path.
