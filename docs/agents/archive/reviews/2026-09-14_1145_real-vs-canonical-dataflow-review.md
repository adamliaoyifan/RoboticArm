# 2026-09-14 -- Real compressed path versus canonical data-flow contract

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Compared `origin/ros2_humble` at `48e034b` with the normative sensor pipeline
and current simulation path. The real D555 design matches the intended
algorithm boundary: one preprocessor owns RGB/depth pairing and bounded
history, aligned 16UC1 depth is mandatory, CameraInfo and RGB-D are emitted
under one stamp/frame, downstream nodes consume only preprocessed products,
camera PointCloud2 is excluded, and backend selection is configuration.

It is not literally compliant with two current normative details. First,
`d555_host_stamp` overwrites the hardware stamp with `now()` in the synchronized
receive callback. That is a common host receipt-group stamp, not demonstrably
the source acquisition stamp required for stamped TF during motion. It is safe
only under a proven settle gate or after retaining/calibrating the hardware to
host clock relation. Second, compressed JPEG/PNG decode materializes new pixel
arrays; it cannot satisfy the raw canonical path's payload-identical/no-full-
frame-copy rule. The architecture must either define compressed transport as an
explicit adapter exception with one bounded decode, or move decompression to an
upstream adapter and keep the current preprocessor raw/zero-copy contract.

The live D555 profile also has `motion_gate.enabled=false`, uses 640x360 at
15 Hz, best-effort compressed input, 50 ms pairing tolerance and 150 ms wait,
whereas current simulation uses raw 16UC1/RGB images, 640x480 near 30 Hz,
simulation time, reliable canonical depth output, 5 ms pairing tolerance and
60 ms wait. These are backend/profile differences, but SIM-R1-6 must measure
and justify them rather than claim byte-identical runtime behavior.

Recommended R1-6 contract: require identical post-preprocessor schemas,
geometry/map behavior and fail-closed reason codes; require exact uint16 depth
round-trip; allow bounded JPEG-induced RGB differences; enforce one decode
boundary; retain original hardware stamp plus host receipt/mapped stamp or
require settled-only geometry until clock mapping is proven; and enable or
externally prove the motion-settle gate before geometry integration.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `docs/architecture/motion_compensation.md`
- `src/luggage_perception/config/sensor_preprocessor.yaml`
- `src/luggage_gazebo/launch/sim_world.launch.py`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/d555_host_stamp_node.py`
- `origin/ros2_humble:elfin_humble_ws/src/luggage_perception/config/preprocessor_d555_live.yaml`
- `origin/ros2_humble:elfin_humble_ws/src/luggage_perception/scripts/sensor_preprocessor_node.py`
