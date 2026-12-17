# Perception module architecture

How perception and planning code is split into layers, who owns state, and what
an algorithm class is allowed to hand out.

## Two layers

The split is by **role**, not by mixing eval into the live detect path.

| Layer | Role | May import | Owns |
|---|---|---|---|
| Algorithm module | the maths | numpy, stdlib, other algorithm modules | computation and state |
| Node module | the ROS surface | rclpy, messages, tf2, algorithm modules | topics, services, actions, parameters, TF |
| Eval module | N-trial gates, dumps, YOLO windows | algorithm modules, numpy, stdlib | reports; never a published pose |

Eval code lives in
[luggage_perception/eval/](../../src/luggage_perception/luggage_perception/eval/)
(`detection_accuracy`, `detection_gate_sampling`, `yolo_window_stats`).
Its tests are in
[test/eval/](../../src/luggage_perception/test/eval/).
Drivers (`scripts/detection_gt_gate_run.py`, `scripts/yolo_two_class_window.py`)
import that package. `DetectLuggage` must not.

The package must stay importable without a ROS environment. That is what makes
`test/test_*.py` runnable under plain `pytest`, and it is why
[luggage_box_estimator.py](../../src/luggage_perception/luggage_perception/luggage_box_estimator.py)
and [motion_stability_filter.py](../../src/luggage_perception/luggage_perception/motion_stability_filter.py)
have no ROS imports today.

Node modules may live in either place:

- `<pkg>/scripts/*.py`, installed via `install(PROGRAMS ...)`, as
  [luggage_detector_node.py](../../src/luggage_perception/scripts/luggage_detector_node.py) does; or
- `<pkg>/<pkg>/*.py` exposing `main()`, with a few-line executable wrapper in
  `<pkg>/scripts/`, as
  [scene_tf_publisher.py](../../src/luggage_description/luggage_description/scene_tf_publisher.py)
  and `zero_joint_state_publisher.py` do.

The second form is preferred for anything worth importing in a test. It comes
with one obligation: keep `rclpy`, `tf2_ros`, and message imports **inside** the
functions or the node class, so importing the package still works without ROS.

Rules:

- No `rclpy`, `rospy`, `tf2_ros`, or message imports in an algorithm module,
  including lazy imports inside a method. If a class needs a transform, the
  node looks it up and passes plain numbers in. Building `Marker` or
  `ColorRGBA` inside an algorithm class is a violation even when the import is
  deferred.
- No `rospy` in code that is built. A `rospy` file that is **not** listed in
  its package's `install(PROGRAMS ...)` is an unported ROS 1 reference: read
  it, port it, never extend it. `scripts/ros1_reference/` is one such holding
  area, but `luggage_planning/scripts/` and `luggage_packing/scripts/` still
  hold unported files directly.
- A node holds no algorithm state of its own. It converts messages to plain
  arrays, calls the class, converts the result back to messages.
- Nodes stay thin. If a node file grows past roughly 500 lines, the logic
  inside it belongs in an algorithm module. The ROS 1
  `motion_planner_node.py` (~3200 lines) is the anti-pattern being retired.

### Message adapter modules

The detector's node boundary delegates parameter declarations to
`detector_parameters`, bounded latest-frame retries to `detection_window_selection`,
and replay capture to `detector_frame_capture` (message adapter) and
`detector_support_capture` (support capture coordinator). The node snapshots its
buffers under their locks before passing inputs; capture modules do not receive
the node or inspect its private state. `PlatformFreeDetector` exposes immutable
`support_history_snapshot()` and `support_history_status()` diagnostics; consumers
must not reach into its stability filter. Shared optional allocator maintenance
lives in `allocator_maintenance`, outside perception algorithm state.

The conversion a node performs may be lifted into its own module when it
grows past a few helpers. Such a module is **node-layer**, not an algorithm
module: it imports messages at the top level by design, and the "no ROS
imports" rule does not apply to it.

[ros_message_adapters.py](../../src/luggage_perception/luggage_perception/ros_message_adapters.py)
is the reference. It converts `sensor_msgs` to and from the structures in
[sensor_types.py](../../src/luggage_perception/luggage_perception/sensor_types.py)
and nothing else: no buffering, no pairing, no publishing. `SensorPreprocessor`
must never import it, which is what keeps the core testable without ROS.

Two obligations come with the split:

- The intermediate structure carries enough to rebuild an equivalent message.
  `CameraInfoFrame` holds `rectification` / `projection` verbatim for this
  reason; deriving them from `fx/fy/cx/cy` at encode time silently discards a
  driver's real rectification.
- A decoder returns `None` for a layout it does not support, and the node
  drops the message. It must not fall back to a guess. A structurally valid
  message carrying zero points is not an error and decodes to an empty array;
  conflating the two would let a dropout publish as valid geometry.

These modules are worth testing directly. Byte-level unpacking is where
layout bugs hide: `PointCloud2` field offsets inside `point_step`,
endianness, and truncated buffers are all invisible until a specific driver
sends a specific layout. See
[test_ros_message_adapters.py](../../src/luggage_perception/test/test_ros_message_adapters.py),
which guards the module behind `pytest.importorskip("sensor_msgs")` so the
ROS-free suite still runs under plain `pytest`.

## State ownership: update and copy out

An algorithm class that carries state across calls must expose exactly this
shape:

```python
class Foo:
    def __init__(self, ...):
        self._output = None          # private, never handed out

    def update(self, data, stamp, frame_id):
        """Compute and store. Returns nothing, or a small status value."""

    def copy_output(self):
        """Return an independent copy. Caller mutation must not corrupt state."""
```

- Internal buffers stay private (`_name`).
- Getters return copies. Returning `self._array` is a defect: the caller can
  mutate the class from outside, and two consumers then race.
  `MotionStabilityGate.diagnostics()` and `last_stats` already return `dict(...)`
  copies; follow that.
- `update` never publishes and never blocks on I/O.

Current violation to fix when touched:
[semantic_segmenter.py](../../src/luggage_perception/luggage_perception/semantic_segmenter.py)
exposes `instance_map` as a direct reference to `self._instance_map` and its
`segment(rgb_image)` neither takes nor returns a stamp.

## Every output carries a stamp and a frame

Any value that leaves an algorithm class and describes the world must carry:

- `stamp`: the acquisition time of the **input data**, not `now()`.
- `frame_id`: the coordinate frame the numbers are expressed in.

The `now()` prohibition applies to derived and forwarded data: a mask, a cloud,
a detection, or a republished image inherits the stamp of the measurement it
came from. A node that **originates** data with no upstream measurement may
stamp with the current clock; `zero_joint_state_publisher` synthesising a
`JointState` is the legitimate case. Republishers do not qualify:
[depth_image_republisher.py](../../src/luggage_gazebo/scripts/depth_image_republisher.py)
correctly copies `msg.header` through.

For 2D results (masks, bounding boxes) the frame is the image's optical frame
and the stamp is the image stamp. For 3D results the frame must be the frame
the points were actually transformed into, which is not always the frame in the
incoming header; see [sensor_data_pipeline.md](sensor_data_pipeline.md).

Publishing with `stamp = now()` breaks TF lookups and alignment downstream, and
it is invisible while the arm is parked. Do not do it, even in a stub.

## ROS interface surface

New topics, services, and actions go through `luggage_msgs`. The service versus
action split, timeouts, cancel semantics, and idempotency are already fixed in
[phase2_interfaces.md](../status/phase2_interfaces.md); this document does not
restate them. Short queries stay services (`DetectLuggage`, `GetCurrentBox`),
long motions are actions (`PlanMotion`, `GoToRobotPose`).

`SyncedObservation` is a private Python object owned by the preprocessor.
Keep it out of `luggage_msgs` and downstream modules. Pass the selected
`Image` and `CameraInfo` products with their acquisition identity. Separate
processes use ROS topics. The optional composed process passes immutable
references and retains a status channel. Both transports enforce the same
pairing and identity checks. See [pickup and recording](pickup_recording.md)
for request windows, failure handling and the local writer's responsibilities.

Backend adapters (for example the Gazebo depth metre-to-millimetre
republisher) may rewrite a **single** stream. Cross-stream pairing stays in
the preprocessor.

## Task epoch versus visual track id

`generation` / `instance_id` on segmenter YOLO and stats are a **task epoch**:
the latest `/luggage/current_box` JSON (`id` + `generation`) copied onto the
RGB frame at ingest. They are not `instance_map` pixel labels and not a visual
multi-object track id. `CargoInstanceTracker` remains a one-slot centroid
associate.

`/luggage/current_box` is an optional TRANSIENT_LOCAL `std_msgs/String`. Sim
spawn publishes it. Hardware may omit it; then every assembled frame is
`generation=0`, `instance_id=""`, and DetectLuggage skips the instance gate
until a message is seen. The camera `SensorPreprocessor` does not subscribe
this topic. Segmenter ingest is latest-at-ingest, not an exact-stamp pairer.

The segmenter node owns ingest: it subscribes preprocessed colour and optional
`current_box`, assembles one `FrameObservation`, then
`SemanticSegmenter.update(..., generation, instance_id)`. Mask, YOLO, overlay,
and the rate-limited `stats_json` (default `stats_publish_hz: 1.0`) all read
one `SegmenterOutput`. The stats timer must serialize that pending record; it
must not rebuild from `out.stats` plus stamp and frame_id.

## Node parameter conventions

- Declare every parameter with `declare_parameter` and a default; read it once
  into a private field in `__init__`.
- Anything that depends on the simulation backend behaving differently from
  hardware must be a parameter, not a constant. The Gazebo point-cloud
  `data_frame` (`camera_link` despite an optical header) is a preprocessor
  parameter; evidence lives in
  [m2_perception_occlusion_problem.md](../status/m2_perception_occlusion_problem.md).

## Source-bound cargo observation partitions

A cargo observation partition binds exact-acquisition colour-aligned RGB,
depth, per-frame instance mask, calibration and optical-to-container TF.
Deproject once and retain point-to-source-pixel indices; label0 and other
instances remain in the cloud. Its labels are local to that frame, never
physical cargo identity or permission to replace O occupancy. No guessed
support completion, nearest-stamp join, latest TF or task-label substitution.
The acquisition service is read-only and cannot move hardware or write maps.
Later O consumption must use these exact point bytes and obtain source-bound
owner provenance, conditional unique same-cargo association and native scene
admission. A partition alone authorizes no obstacle removal.

An upstream instance mask may be a filled detector rectangle, rather than a
measured object contour. Its frame-local label proposes a region; it cannot
prove that every labelled depth return belongs to cargo. Downstream association
must qualify actual visible geometry and ambiguous/background returns before
asserting contributor ownership. Calibration must describe the actual image
model: colour alignment does not establish rectification. A pinhole-only
consumer must reject nonzero distortion rather than silently zero coefficients.

`eval/cargo_acquisition_audit.py` and `eval/cargo_bag_audit.py` are offline
source-coverage diagnostics, invoked by `scripts/audit_cargo_bags.py`. They use
recorded native schemas without starting ROS or changing raw bags, planning,
robot or O state. Exact timestamp coverage, reported shape spread and historical
held detections are not independent pose accuracy or physical identity evidence.

## Observed O robot-return adapter

The explicit Gazebo `joint_operation` composition routes both stationary optical
and LiDAR endpoints through `observer_self_mask_node` before the sole O owner.
This C++ node is an adapter to MoveIt's existing `ShapeMask`; it introduces no
custom geometric classifier. It loads the identical expanded URDF/SRDF used by
planning, including every collision shape and its collision-origin transform.
Scale is 1; additional padding defaults to 0. The explicit Gazebo composition
derives a simulation-only bound from half the URDF sensor's declared range
resolution (currently5mm for a1cm bin), records its source and rejects invalid
metadata. Saved full-model replay shows sub-mm positive own-surface residuals
that exact containment misses. Mesh containment follows MoveIt's body
representation; neither this bound nor that representation is a measured
real-sensor error calibration.

Every body transform must resolve at the cloud's original acquisition stamp in
the original physical cloud frame before invoking the mask. Missing/invalid TF
refuses the entire frame, because the upstream mask may otherwise retain a
previous body transform. No latest-TF fallback is allowed. Removed endpoints
remove their whole ray; no infinite endpoints or free-space rays are fabricated.
Outside endpoints retain all fields and the original frame/stamp. The node
publishes source stamp, model digest, body count, robot-hit count, clipped count
and refusal reason on `/luggage/observation/self_mask_status`. Unmasked topics
remain available for bounded failure evidence. The adapter never edits existing
O voxels and never masks cargo or static ULD geometry.

The ROS 2 adapter uses MoveIt `ShapeMask`. The hand-configured Python
`RobotSelfPointFilter` remains available for separate point filtering.
This integration is qualified by native behavioral tests (nonzero collision
origin, external point retention, missing-one-body-TF refusal), saved full-model
cloud replay, and separate full-model end-to-end evidence. Passing the adapter
checks alone is not a completed loading cycle.

## Stationary box geometry history and freezing

`geometry_window.StationaryGeometryWindow` owns bounded same-instance, ordered
acquisition history. Positions are world XYZ, orientation is measured world yaw,
and dimensions are body extents. The detector retains lateral body extent and
observed bottom in a constant-size first-yaw box; nominal top stays at the
current observed contact plane. Top variation is reported as repeatability
evidence, never used to move suction contact. Smaller/occluded later estimates
cannot silently shrink already observed lateral extent or raise the bottom;
identity/generation changes or explicit loss of the stationary-box premise reset
it. Frame medians and spreads report repeatability only, not calibrated absolute
accuracy. Observed lid extent is not automatically the complete physical body.
Additional pre-pick views and independent body-error calibration remain separate.
Vacuum-on/attached ends pickup history accumulation; release starts a fresh
stationary window. Retained operation geometry is unaffected by stream updates.

The observed suction plane/support cells remain the current original acquisition;
body history never fills support cells or updates acquisition time. Whole-operation
preparation freezes one matching detection/domain and its attachment. New sensor
frames do not overwrite that operation. Selected placement is admitted at its
actual pose; changed collision geometry requires native trajectory recertification.

## Detector acquisition and lifetime

The detector serializes input admission, session changes and publication.
`AcquisitionBuffer` parks an exact YOLO/cloud join while waiting for its
aligned depth, configured instance mask and (for station preview) labels.
The existing support timeout also bounds this wait. Each queue item freezes
the camera epoch, session, box ID and generation, integer nanosecond key,
contact/camera digest, intrinsics, status gate and available sensor payloads.
Local and DDS messages are borrowed read-only. A missing configured instance
mask rejects dynamic estimation. The explicit `use_instance_mask:=false`
profile retains the bbox path. A late neighboring sample cannot repair a job.

`DetectorWorkers` gives the evaluator one owner in all three pickup modes.
With `async_suction:=true`, a geometry worker publishes the preliminary
BoxTopEstimate and submits the same acquisition to SuctionWorker. An early top
is not a measured floor or an accepted pickup. The final consumer rechecks
identity, expiration and request eligibility before changing platform history
or publishing. Diagnostics format observations without selecting or recording
a service read.

Changing boxes revokes queued work, frame history, receipts and suction
contexts. A valid station floor can survive that transition. A clock rollback
or changed calibration also clears the floor and support history. Conflicting
floor evidence revokes the active observation and requires a detector restart.
The optional RGB change gate waits for the next completed detection in the
frame window before the service selects a frame, bounded by 0.5 seconds.
Completed request IDs bind to this session as well as box and camera epochs.
After revocation, a duplicate receives EXPIRED with no prior luggage.
Only node destruction closes workers and completes outstanding observations
with SHUTDOWN. The two workers share a two-second join deadline.

## Optional event-driven pickup

The shared pick_observe launch keeps four node names and parameter scopes.
`pickup_mode:=continuous` preserves the existing launch. In `request` mode
the detector selects a fresh observation while inference continues. In
`event` mode ObservePickup or DetectLuggage opens one bounded window and
a resident segmenter runs only on admitted frames. The window deadline uses
the local monotonic clock. Its internal notification must stay on the
perception host. Clients use the action result and its acquisition identity.
The in-process executable shares immutable inputs without changing the
estimator or the exact frozen-view service. It shares a failure boundary too,
so a failed stage requires restarting the whole pickup process.
