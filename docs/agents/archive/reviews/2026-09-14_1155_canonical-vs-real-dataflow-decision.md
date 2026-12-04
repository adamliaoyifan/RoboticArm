# 2026-09-14 -- Canonical versus real sensor data-flow decision

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Keep the existing canonical sensor architecture as the normative long-term
design. Reuse the remote real-cell implementation as a hardware transport
adapter, not as a replacement architecture.

The canonical design has the stronger ownership boundary: backend adapters
produce one canonical colour-aligned RGB-D acquisition; one preprocessor owns
pairing, bounded history, frame validation and motion state; downstream
algorithms see identical products and never know whether the source was
Gazebo, live D555 or replay. Its acquisition-stamp and fail-closed TF rules are
necessary for eye-in-hand geometry and cannot be traded for convenience.

The real implementation solves genuine deployment problems and should be
retained: raw-only D555 driver to avoid image_transport crashes, LAN/bag JPEG
and lossless depth PNG, host-clock normalization, explicit QoS, and no camera
PointCloud2. Its weak points are treating receive-callback `now()` as the data
stamp, decoding transport inside the preprocessor node, and disabling the
motion gate. Those are acceptable temporary deployment constraints only when
made explicit; they should not redefine the algorithm contract.

Target composition:

`D555 raw hardware topics -> D555 transport/time adapter -> canonical paired
RGB-D messages -> shared preprocessor core -> shared perception/map/planning`.

The adapter may compress for the LAN and decode once at the receiving edge.
It must preserve both original device acquisition identity and mapped host
time, or mark timing quality insufficient and require settled-only geometry.
The canonical preprocessor output contract, exact stamp joins, bounded rings,
stamped TF, motion gate and downstream node set remain common to simulation,
hardware and replay.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `docs/architecture/motion_compensation.md`
- `docs/agents/reviews/2026-09-14_1135_ros2-humble-compressed-reference-for-sim-r1-6.md`
- `docs/agents/reviews/2026-09-14_1145_real-vs-canonical-dataflow-review.md`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/launch/d555_rgbd.launch.py`
- `origin/ros2_humble:deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/d555_host_stamp_node.py`
