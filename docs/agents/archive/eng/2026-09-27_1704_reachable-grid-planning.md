# 2026-09-27 — reachable-grid path priors

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Trajectory-prior feasibility for the IKFast task grid. The grid is on disk.
This note does not change `docs/architecture/placement.md` or
`motion_executor`.

## Pointers

- `src/luggage_planning/luggage_planning/reachable_task_grid.py`
- `src/luggage_planning/data/reachability_ikfast/workspace_ikfast.npz`
- `src/luggage_planning/data/reachability_ikfast/task_reachable.npz`
- `src/luggage_planning/data/reachability_ikfast/task_reachable.yaml`
- `docs/architecture/placement.md`
- `docs/agents/eng/2026-09-24_1521_reachable-grid-design.md`

## What was stored

`workspace_ikfast.npz` holds 196930 tool-down poses in `elfin_base_link`
(yaw 0 and pi/2, 0.05 m). Each pose keeps the joint branch nearest the
observe seed. `n_solutions` is the number of in-limit branches, up to 8.
The sample box covers the container hull after the current `scene_tf`
(`y` to -2.5 m, `z` from -0.5 m).

`task_reachable.npz` is the dense container grid `(30, 40, 30, 2)`.
22445 cells are reachable. 45955 interior cells have no kept solution.
4101 solutions were dropped because the forearm or wrist crossed a closed
container face. `occupied_count` and `opening_hops` are not in the file.

728 of 800 reachable or marginal cells in the 0.15 m atlas land on a
reachable cell here. The other 72 are poses the `maxcasedepth=1` solver
does not return.

## Feasibility

Search runs on usable cells of this grid: status reachable or marginal,
`occupied_count == 0`, and `opening_hops` finite. Edges are the 6
face-neighbors that are also usable. The start is pickup retreat snapped
to the nearest usable cell, or an opening-face entry cell when retreat is
outside the grid. The goal is the chosen placement cell.

Three shortest paths, with different edge costs, are the priors: short
length, prefer high `iz`, and prefer distance from occupied cells. Each
waypoint already has a seed. A prior that sweeps into an occupied cell is
discarded. The rest are ordered by clearance, path length plus joint
travel, and payload section against the corridor. MoveIt then smooths and
time-parameterizes. The grid has no time.

At this size three shortest paths are a millisecond-scale query. The place
cycle does not call IKFast again. Collision-free selection plus safety and
efficiency terms match the path selector in `docs/architecture/placement.md`.
Live `motion_executor` still plans one cartesian segment plus one
RRTConnect fallback and does not read this grid (`RS-27`).

## Advantages

- IK for the grid is offline.
- The deepest band is one contiguous index list, lowest `iz` first.
- A placed box updates `occupied_count` only.
- Several priors separate a short path, a high transit, and a path that
  stays away from placed boxes.
- Time parameterization starts from a joint seed at each waypoint.

## Limits

- IKFast does not know about collisions. The closed-face drop is a link-origin
  test, not a mesh sweep. A link can still pass a wall between origins.
- The 0.05 m polyline is not the executed trajectory. Smoothing can create
  a new contact, so the occupancy sweep stays mandatory.
- Adjacent cells can switch IK branches. Check the joint step before time
  parameterization and use another stored branch when `n_solutions` is
  greater than one. Only one branch is stored in the task grid.
- `maxcasedepth=1` omits some degenerate poses the numerical atlas reaches.
- `transit_seeds` currently copies `contact_seeds`. A raised transit layer
  was not sampled.
