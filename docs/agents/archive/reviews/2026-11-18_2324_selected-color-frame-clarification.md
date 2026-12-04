# 2026-11-18 -- Exact selected color frame clarification

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only clarification of GEN4 acquisition evidence and its actual consumers.
The selected stamp is `498697000000` ns. The box3 acquisition manifest contains
15 color records from `497706000000` through `498630000000` ns, but no color
record at the selected stamp. Depth and semantic mask each contain 16 records,
including that stamp. Earlier wording suggesting no color image anywhere in
the one-second history is incorrect; the missing datum is one exact selected
frame. Original frozen reports and verdicts remain unchanged.

The topic is `/luggage/preprocessed/camera/color/image`, ROS type
`sensor_msgs/msg/Image`. Decoding the last retained color record with the
production wrapper yields `rgb8`, width640, height360, step1920,
691200 pixel bytes and frame `camera_depth_optical_frame`. These are observed
properties of the retained neighbor, not decoded properties of the absent frame.

`sensor_preprocessor_node` publishes the stream. `semantic_segmenter_node`
subscribes and passes the color frame to segmentation, producing mask,
instance mask and detections. `luggage_detector_node` separately subscribes
for its RGB view/association buffer. The simulation driver independently
subscribes for passive acquisition evidence; the runner audits those saved
inputs. Missing collector evidence alone does not prove that product consumers
missed the same frame. These perception source files are unchanged between
the GEN4 source revision `c4b72876` and current `7859b18a`.

No simulation, code edit or rejudgment was performed. Producer publication,
per-subscriber reception, eviction and freeze ordering for the historical
missing frame remain unresolved.

## Pointers

- `docs/status/evidence/post_refactor_acceptance/20261118/attempt04/three_box_start01/driver/pickup_acquisition_3/manifest.json`
- `src/luggage_perception/scripts/sensor_preprocessor_node.py`
- `src/luggage_perception/scripts/semantic_segmenter_node.py`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `src/luggage_gazebo/luggage_gazebo/acquisition_capture.py`
- `scripts/production/suction_input_evidence.py`
