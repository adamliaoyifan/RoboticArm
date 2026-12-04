# 2026-09-24 — reachable grid design

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Design reference for a reachable-cell grid used by placement selection and
coarse place-path priors. IKFast sampling has not been run. This note does
not change the live placement contract in `docs/architecture/placement.md`.

## Pointers

- `docs/architecture/placement.md`
- `src/luggage_planning/luggage_planning/reachability_atlas.py`
- `src/luggage_planning/scripts/reachability_atlas_builder.py`
- `src/luggage_planning/luggage_planning/atlas_runtime.py`
- `763361d`

## Scope

Record the storage layout and the later planning approach so a later change
has one reference. Do not treat this file as permission to replace the live
0.15 m atlas or the current `motion_executor` path.

Two stored products:

1. `workspace_ikfast.npz` — every sample IKFast solved in `elfin_base_link`.
2. `task_reachable.npz` plus `task_reachable.yaml` — the dense grid of samples
   whose tool center lies inside the container for the current `scene_tf`.

Session occupancy stays in memory. It is not written back into either file.

## Cell layout

Logical fields:

```text
status            uint8   0 unknown, 1 unreachable, 2 marginal, 3 reachable
occupied_count    uint8   session only; 0 means the cell may be selected
opening_hops      uint16  session only; 0xFFFF means no free path to the opening
shelf_depth       implied by axis 0; larger is farther from the opening
height            iz
contact_seed      float64[6]
transit_seed      float64[6]
```

Physical layout is parallel contiguous arrays, C order, not an array of
objects and not a point list. The opening axis is dimension 0:

```text
shape = (n_depth, n_across, n_height, n_yaw)
n_yaw = 2          # tool-down yaw bins 0 and pi/2
resolution = 0.05  # metres, same as the placement grid
```

The deepest band is `array[n_depth - 1]`. Locating it is one index, not a
search.

Index conversion, stored in the yaml as `origin_d`, `origin_a`, `origin_z`:

```text
id   = floor((x - origin_d) / resolution)   # axis 0, larger is deeper
ia   = floor((y - origin_a) / resolution)
iz   = floor((z - origin_z) / resolution)
iyaw = 0 or 1
```

When the container opening sits on the high-index side of that axis,
`shelf_depth = (n_depth - 1 - id)` is the wrong direction: store depth so
that index `n_depth - 1` is the back wall. `opening_at_high_index` in the
yaml records which end is the door. Height is `iz`. Lower `iz` is closer to
the floor.

After load, build one contiguous index list per depth, ascending `iz`,
containing only cells with `status >= 2`:

```text
by_depth[d]: uint32[]
```

Selection starts at `by_depth[n_depth - 1]`. A placed box increments
`occupied_count` and does not rebuild `by_depth`.

A cell is usable when `status` is 2 or 3, `occupied_count == 0`, and
`opening_hops != 0xFFFF`. Seeds are read from
`contact_seeds[id, ia, iz, iyaw]`.

## Disk

`workspace_ikfast.npz` is sparse and holds only successful solves:

- `base_position` float32[N, 3] in `elfin_base_link`
- `yaw_bin` uint8[N]
- `joints` float64[N, 6], the one branch kept for that sample
- `n_solutions` uint8[N]

`task_reachable.npz` is the dense container grid:

- `status` uint8[n_depth, n_across, n_height, n_yaw]
- `contact_seeds` float64[same shape + (6,)], NaN where unreachable
- `transit_seeds` float64[same shape + (6,)]

`task_reachable.yaml` carries `resolution`, `origin_d`, `origin_a`,
`origin_z`, `shape`, `yaw_bins`, `opening_at_high_index`, `scene_tf_hash`,
`geometry_hash`, `urdf_hash`, `ikfast_solver`, and `payload_size`.

`occupied_count` and `opening_hops` are allocated after load, starting at 0
and `0xFFFF`. Boxes already inside the container are marked with the same
volume rule before the first placement. A replay dump, when needed, is a
separate `occupied_delta.npz`: `index` uint32[M, 4] as
`(id, ia, iz, iyaw)`, `delta` int8[M], plus `map_revision`.

Marking rule: positive volume overlap between the carried payload and a
placed box increments `occupied_count`. Face contact on the lid does not.
Undoing one box decrements. A second box covering the same cell keeps the
count above zero.

## How the files are produced

The solver is `fixed-openrave:ikfast`, IK type `Transform6D`, from the Elfin
base to the suction contact. IKFast returns joint solutions only. It does
not test collision.

1. Sample the base-frame reach envelope at 0.05 m and both yaw bins. Keep a
   solved sample in `workspace_ikfast.npz`. Choose the branch closest in
   joint space to an already solved neighbor. With no neighbor, keep the
   branch closest to the observe seed and record the other solutions only
   as `n_solutions`.
2. Transform the container inner AABB into `elfin_base_link` with the
   current `scene_tf`. Keep solutions whose tool center lies inside that
   volume, transform them back into the container frame, and fill
   `task_reachable.npz`. An empty cell is `status = 1`.
3. Reject cells whose FK links or nominal payload leave the inner container,
   even if the tool center is inside. That test is outside IKFast.
4. A `scene_tf_hash` mismatch discards `task_reachable.npz` and recrops from
   `workspace_ikfast.npz`. The workspace file is not rebuilt when the
   container moves.

The existing `s20_container_collision_aware` atlas stays as the live 0.15 m
prior. Its seeds are not copied cell-by-cell into this 0.05 m grid. Axis
order and resolution differ.

## Place order

Among usable cells the order is lexicographic:

1. Larger `shelf_depth` first, so the back of the container is filled before
   the opening.
2. Smaller `iz` first inside that depth.
3. The existing support, clearance, and compactness score only breaks ties
   inside the same depth and height.

A lower cell near the opening must not outrank a deeper cell. Outer boxes
would then block the inner cells.

## Coarse path priors

After a cell is chosen, search the same grid. Nodes are usable cells. Edges
join 6-neighbors that are also usable. The start is the pickup-retreat pose
snapped to the nearest usable cell. When retreat lies outside the grid, the
first segment joins it to an entry cell on the opening face. The goal is the
chosen placement cell.

Three shortest paths, each with its own edge cost, supply the priors: short
length, prefer high `iz`, and prefer distance from cells with
`occupied_count > 0`. Each waypoint already carries a joint seed.

A prior that sweeps into an occupied cell is discarded. The rest are ordered
by clearance, path length plus joint travel between seeds, and payload
section against the remaining corridor and opening. The winner is a
polyline plus seeds. MoveIt locks joint solutions from those seeds, then
smooths and time-parameterizes. The grid has no time, speed, or acceleration.

`opening_hops` is recomputed with the existing opening wavefront over cells
that are still reachable and have `occupied_count == 0`. A cell the wave
cannot reach is not a candidate even when its tool center does not intersect
a box.

## Feasibility

At 0.05 m the container grid is thousands to a few tens of thousands of
cells. Three shortest paths on that graph are a millisecond-scale query.
Seeds are already stored, so the place cycle does not call IKFast or KDL on
the whole grid. `fixed-openrave:ikfast` is the intended solver image;
sampling itself is offline. Collision-free selection, a safety term, and an
efficiency term match the path-selector description in
`docs/architecture/placement.md`. The live `motion_executor` still plans one
cartesian segment plus one RRTConnect fallback and does not read this grid
(`RS-27`). Adopting the priors is new behavior, not a rename of that path.

## Advantages

- The place cycle does not re-solve IK for the grid.
- The deepest band is one contiguous slice.
- A placed box updates `occupied_count` only. The path graph shrinks with
  the free cells.
- Several priors separate a short path, a high transit, and a path that
  stays away from placed boxes.
- Time parameterization starts from a joint seed at each waypoint.

## Limits

- IKFast does not know about collisions. Cells that pierce the container
  wall stay reachable unless the FK rejection step runs.
- The 0.05 m polyline is not the executed trajectory. Smoothing can create
  a new contact, so the occupancy sweep remains mandatory.
- Adjacent cells can switch IK branches. Joint jumps have to be checked
  before time parameterization, using another stored branch when one exists.
- Payload-volume marks do not see the elbow. Path search still tests the
  stored seed's links against placed boxes.
- `workspace_ikfast.npz` can be large. Only `task_reachable.npz` is loaded
  online.
- The live 0.15 m atlas cannot be resized into this grid by copying cells.

## Not in this change

No solver was generated, and no npz was written. `placement.md` is unchanged.
A later implementation uses this note as the format reference and supersedes
it in a new eng note if the layout changes.
