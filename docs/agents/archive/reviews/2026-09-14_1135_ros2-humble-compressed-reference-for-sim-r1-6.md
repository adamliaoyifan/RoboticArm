# 2026-09-14 -- ros2_humble compressed RGB-D reference for SIM-R1-6

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Fetched and inspected `origin/ros2_humble` at
`48e034b8a0445bf841003938d9dd82f7c64961a1`. The real D555 path does use
compressed RGB-D as the production preprocessor input, with an important
boundary distinction:

- `realsense2_camera_node` stays on raw image_transport because forcing the
  D555 wrapper onto compressed-only plugins caused a SIGSEGV;
- `d555_host_stamp` subscribes the hardware raw synchronized pair, assigns one
  host ROS stamp, and publishes color JPEG plus lossless 16UC1 depth PNG on
  canonical `.../image_raw/compressed` topics; raw canonical publication is
  off by default;
- `preprocessor_d555_live.yaml` selects those compressed topics and sets
  `input.use_compressed=true`;
- the same production `sensor_preprocessor_node` selects `CompressedImage` at
  its input adapter, decodes exactly once into `RgbFrame`/`DepthFrame`, then
  publishes the existing canonical preprocessed `Image` topics consumed by
  downstream production perception;
- replay may instead use `d555_decompress` to restore canonical raw topics.

This is a concrete SIM-R1-6 backend-adapter precedent: do not fork the
orchestrator, exploration policy, mapper or downstream perception nodes by
backend. Keep compression, clock normalization, QoS and topic names in the
sensor/profile adapter. Simulation may feed raw images and hardware may feed
host-stamped compressed images into the same preprocessor and identical
algorithm path.

SIM-R1-6 should incorporate static and replay parity checks for identical
decoded payload stamps/frame IDs, lossless depth values, shared geometry hash
and map result, and identical production node/executable lists after excluding
backend-only providers. It must also check QoS compatibility and prove there is
only one decode boundary. Color JPEG cannot be expected to be byte/pixel exact;
parity should compare contract fields and bounded algorithm outputs. Depth PNG
must decode exactly as uint16 millimetres. Hardware live acceptance remains a
later gate per the existing R1-6 split; these references are sufficient to
implement and statically/test-fixture validate the composition now.

## Pointers

- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/launch/d555_rgbd.launch.py`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/d555_host_stamp_node.py`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/rgbd_codec.py`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/d555_decompress_node.py`
- `origin/ros2_humble:elfin_humble_ws/src/luggage_perception/config/preprocessor_d555_live.yaml`
- `origin/ros2_humble:elfin_humble_ws/src/luggage_perception/scripts/sensor_preprocessor_node.py`
- `docs/plans/sim_r1_production_orchestrator_exploration.md`
- `docs/agents/reviews/2026-09-10_1449_undispatched-plan-rebaseline.md`
