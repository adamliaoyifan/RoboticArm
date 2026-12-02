# Fortress GPU lidar indexed angular grid

The upstream `GpuLidarSensor.cc` is from gz-sensors tag
`ignition-sensors6_6.9.0`, Apache-2.0. `upstream_files.json` binds the exact
source URL and original SHA-256; `indexed-angles.patch` records the complete
delta. All other sensor components remain the installed Fortress libraries.
CMake requires base version 6.9.0 and resolves all symbols at build time.

The upstream publisher accumulates horizontal and vertical angles in floats.
Later points therefore diverge from the renderer's requested index-derived
grid. Compute each angle independently in double, then publish the same
float XYZ wire layout. A one-element dimension uses zero angular step.
No measured range, invalid-return treatment, intensity, ring, observation
mask, occupancy rule or geometric safety margin is changed by this component.

Colcon installs the component and its environment hook; no system overwrite
or manual post-install link is required. Production readiness records and
checks the actual loaded sensor library alongside the paired rendering core
and Ogre plugin. Building this file alone does not prove it was selected.

Unmodified-source rebuild versus distro point-cloud parity, indexed angular
controls, one-row native capture and current/old floor/real-obstacle controls
are under `capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction`.
This finite simulation qualification does not establish hardware LiDAR
accuracy or product capacity. Renderer global numerical diagnostics retain
their separate failed verdicts. Requalify the component when upgrading the
base sensor ABI; remove this overlay once upstream provides equivalent behavior.
