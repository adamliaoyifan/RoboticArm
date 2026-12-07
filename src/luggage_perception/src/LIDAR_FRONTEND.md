# LiDAR acquisition frontend

`lidar_admission_and_filter` owns byte-layout validation, stamp freshness,
position-difference motion gates and tag/range rejection. `lidar_fk_deskew`
owns the one-second joint history, interpolation, slicing, full-robot collision
mask and acquisition-time payload mask. Both compile into the ROS-free
`lidar_frontend` STATIC library. MoveIt supplies the actual URDF collision
geometry and FK; no fitted robot volumes are used.

The ROS shell retains the optical subscription and payload service. Until the
launch migration, `direct_lidar_admission=false` preserves the previous stamped
TF mask path. Enable it to use this frontend; `lidar_input_topic` defaults to
`/luggage/observation/lidar_points_unmasked`. Direct hardware input can select
`/livox/lidar`. All cloud callbacks and payload transitions remain serialized
in the default callback group. Joint callbacks use a separate mutually exclusive
group and a short mutex; the cloud callback copies the history. The executor
has two threads. No velocity message field is used.

Defaults: `lidar_frame=livox_frame`, `require_settled=true`, `max_age_s=1`,
`max_joint_velocity_rad_s=1.5`, `min_range_m=0.1`, `filter_livox_tag=true`,
`livox_tag_reject_mask=15`, `deskew_enabled=true`,
`static_joint_delta_rad=0.002`, `max_slice_duration_ms=25`,
`max_slice_origin_travel_m=0.005`. The settled window is 0.5 s with strict
joint displacement below 0.01 rad. Position samples must bracket acquisition
and adjacent sample gaps may not exceed 50 ms (supports 50 Hz and 100 Hz).

A moving scan is split into at most four intervals. Each nonempty 1 ms bucket
uses its center FK for every collision body and the acquisition payload.
Survivors are expressed at the slice center. If four slices cannot satisfy
both limits the whole scan is refused. Every slice is prepared before any is
published. Static/raster/disabled paths preserve the original header stamp.
`self_mask_status` and `lidar_status` report refusals and slice/bucket counts.

Optional structure calibration is disabled when `structure_calibration_file`
is empty. Explicitly reviewed schema 2 JSON contains `reviewed: true`, nonempty
`calibration_id`, `geometry_hash`, `sensor_mount_id`, `frame`, and `planes`.
Each plane supplies unit `normal`, `offset_m`, `bounds_min`, `bounds_max`,
`residual_min_m`, `residual_max_m`, and two-element `range_m`. Coordinates are
in `frame`; this defaults to `structure_frame=container_link` in the shell.
The configured geometry hash and mount identity must match the document.
All planes are evaluated in that named frame using stamped TF. The output
uint8 `structure_terminal` annotates measured endpoints; it does not delete
rays or move endpoints. Schema 1 Python neighborhood calibrations are not
silently reinterpreted as reviewed multi-plane bands.

Offline C++ tests use the repository S20 URDF with the sensor mount and S20
SRDF. The benchmark includes decoding/tag filtering, slice selection, FK and
robot and confirmed payload masking; fixture generation and ROS serialization are outside the timer.
It runs 20 warmups and 200 samples; all deterministic gates must pass and
latency is evaluated by the mean and nearest-rank p99 over those 200 samples.
