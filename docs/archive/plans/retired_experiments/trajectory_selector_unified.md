# Unified trajectory selector

- status: in_progress
- parent: REAL-SCENARIO-20260920
- subtask: MOTION-OCC
- generation: 3
- owner: eng/cursor/grok-4.7
- dispatch_ready: no

Generation 3 adds an independent selector. It does not close `RS-27`.
A scored Gazebo run was not started: a `luggage_gazebo` launch was already
using the machine.

## What landed

- `TrajectorySelector` scores one pool: geometric variants
  (`direct`, `clear_top`, `clear_headroom`, `offset`, `via_clear`) and
  shortest paths on the loaded 0.15 m reachability atlas.
- Grid search uses three edge costs (short, high, clear), penalizes edges
  already used, and drops a path whose cell overlap with a kept path is
  above 0.7. A shortcut is kept only when it is free, joint-continuous,
  and no more expensive under that profile.
- Costs are placement, dimension, safety, efficiency. Dimension is the
  lateral gap to occupied columns, not a second copy of the clearance
  term. Placement is normalized by `placement_score_ref`, so adding a
  worse slot does not reorder the others.
- A hash mismatch yields `GRID_DISABLED_SCENE_TF` or `GRID_DISABLED_URDF`
  and the geometric variants still run. An empty feasible set is
  `PLACE_PATH_INFEASIBLE`.
- `joint_path` on `MotionExecutor` densifies knots, sweeps FK samples when
  occupancy is set, and does not fall back to RRTConnect.
- `motion_occ_eval_driver` calls the selector in-process. `mode: legacy`
  still calls `PlacePathPlanner`.

## Held

- `SelectPlacePath.srv` and `trajectory_selector_node.py` are in the tree.
  They are not on the launch path until `luggage_msgs` is rebuilt. A sim
  is running, so this session did not rebuild or relaunch.
- `place_only` and `place_smoke` still use their own slot choice. The
  scored MOTION-OCC driver is the consumer.
- A1 replay of `2026-09-24_1520` and `2026-09-20_1405` is
  `not_evaluated`: the bundles do not store payload size and joint state.
  See `scripts/replay_trajectory_selector.py`.
- A3 `scripts/motion_occ_place_path_run.sh --n 3` was not run.

## Acceptance still open

A0 pytest covers the graph, the three profiles, the cost split, probe
budget, stable `selection_id`, and the joint-path rejection. A3 remains
the close gate for `RS-27`: `place_ok = 3/3`, no `outside_hull`, and
transit/traverse not using RRTConnect, with at least two grid winners.
