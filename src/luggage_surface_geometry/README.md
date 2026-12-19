# Surface geometry

The Python API uses NumPy and OpenCV without ROS. Install with
`colcon build --packages-select luggage_surface_geometry` and source the workspace.

- `fit_plane(xyz_m, valid=..., reference_axis=...)` fits by orthogonal distance.
  The normal points toward the reference hemisphere. Distances are signed metres
  in input order. Invalid rows remain NaN. Degenerate data returns None.
- `extract_grid(height_m, x, y, cfg, cell_m=..., origin_xy_m=...)` takes whole
  voxel heights above a caller-defined datum, with NaN for unavailable columns.
  X and Y are physical integer indices. Arrays follow the caller's layout.
  Ascending physical Y and X break area ties. The origin is a cell corner.
  Heights and the intercept in z = ax + by + c share the input datum.
  Residuals are vertical millimetres. Label 0 means unassigned, including gaps.
  Use the measured label raster for support geometry, never the outer contour alone.

The local fit admits quantisation ripple. Neighbour jumps limit growth.
A directional two-plateau comparison separates coherent steps from ramps.
The model does not fill gaps or change observed tops. Tilt, local RMS,
adjacency and step gain are segmentation parameters. They do not decide
load-bearing capacity or suction eligibility. Peak-to-valley is descriptive.
