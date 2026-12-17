# Occupancy volume review

Static PNGs of one native occupancy snapshot. The script reads archived files only. It does not start ROS, a browser, hardware, or a simulator.

## Contract

`states.bin` and `active.bin` are `uint8`, x-fastest, shaped `(nz, ny, nx)` from `dimensions_xyz`. The index is `x + nx * (y + ny * z)`. Active codes are 0 unknown, 1 free, 2 occupied. An inactive cell is state 0 with `active.bin` 0. `native.bin` keeps code 3 for that same cell.

A column is occupied when any active voxel is occupied, otherwise unknown when any active voxel is unknown, otherwise free when any voxel is active. Unknown columns are not the set of columns that merely contain an unknown voxel: an occupied column can still hold unknown voxels.

The cell origin is `(origin_xy_container, floor_z_container)`. Cell `(ix, iy, iz)` occupies `[origin + index * 0.01, origin + (index + 1) * 0.01)`. The drawn occupied surface is the top face of the highest occupied cell, which is `surface_z_container`. Non-occupied `columns.csv` `top_z` values of 0 are a sentinel and are not drawn. The axis box on the metric plot is the grid limit, not a measured surface.

R1948 acceptance counts are 11,309 occupied columns, 4,002 free columns, and 14,042 unknown columns. Every active voxel is exactly one of occupied, free, or unknown.

## Check

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest deployment_ws/scripts/occ_view/test_occ_view.py -q
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD` avoids a broken `launch_testing` plugin registration on this Orin. The tests do not need it.

## R1948 pictures

Run from a clean checkout with Python 3.10. `MPLBACKEND` stays `Agg`.

```bash
MPLBACKEND=Agg python3 deployment_ws/scripts/occ_view/render_occ_view.py \
  --case "$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012/4a25856c93" \
  --native "$HOME/RoboticArm-origin-master/docs/status/evidence/g10-planes-r1948-20261216/native" \
  --out "$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g6/occ-view/r1948"
```

The command writes `overview.png`, `occupied.png`, `free.png`, `unknown.png`, `columns.png`, `check.json`, and `RESULT.md`. A missing input exits 2 and records `not_evaluated`. A failed count exits 1 and keeps the check file.
