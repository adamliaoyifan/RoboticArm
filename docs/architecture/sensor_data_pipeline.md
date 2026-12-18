# Sensor data pipeline

Pickup uses the camera clock. The camera preprocessor owns RGB-D pairing,
calibration selection and motion checks. The default occupancy map advances
on LiDAR scans, independently of the pickup request window. A single selected
map owner integrates admitted measurements. The optional optical path follows
the [OCC source policy](#occ-source-modes-and-depth-cadence).

```mermaid
flowchart TD
  camera["D555 or Gazebo RGB-D"] --> adapter["Backend conversion and acquisition clock"]
  adapter --> pre["RGB-D pair, intrinsics and motion gate"]
  joints["Joints and TF"] --> pre
  pre --> seg["YOLO segmentation"]
  seg --> filter["Mask and point filter"]
  pre --> filter
  filter --> detector["Box top and ranked suction contacts"]
  pre --> detector
  seg --> detector
  lidar["Mid-360 or simulated scan"] --> front["LiDAR frontend and self masking"]
  joints --> front
  front --> owner["One occupancy map owner"]
  pre -.-> optical["Optional optical admission and self masking"]
  optical -.-> owner
  detector --> planner["Planning client"]
  owner --> planner
```

The diagram shows data dependencies. [Pickup and recording](pickup_recording.md) defines when a
dependency uses a ROS topic, a local reference or a stored message.

## Observed suction support export

The detector's opt-in `publish_suction_top_domain` publishes
`/luggage/suction_top_domain_v2` (`SuctionTopDomainV2`) beside the exact detection
frame. The record binds integer acquisition nanoseconds, world frame, box and
instance/generation, measured support-derived box geometry, contact-model file
identity, top-plane basis and an immutable whole-cell support bitmap. A bbox
only selects the input region; it is never converted into a rectangular valid
top. A cell is admitted only by the same-acquisition depth, instance region,
winning connected patch and winning plane label together. Missing depth stays
unknown; no plane/rectangle filling or multi-view fusion is implied by export.

The semantic digest covers metadata and every support byte. The one-million-cell
wire cap is a resource bound, not a hole-filling threshold. Missing, mismatched
or unmeasured inputs publish an invalid result for that frame; no previous valid
result is substituted. Joint consumers compare against their independently
supplied detection/model/generation. Observed support alone neither proves seal
quality for a new directed footprint nor authorizes execution. Legacy quality
evaluation stays separate, and existing detection messages are unchanged.

`check_observed_contact_footprint` consumes the actual directed
`world_from_suction_contact_frame`, with the matching physical contact model.
It expands the physical rectangle by the existing configured boundary margin
in contact-frame XY, then projects all four corners into the observed top
basis. Every cell intersecting the resulting convex quadrilateral must be
supported; unknown interior holes and edge notches reject even when all
corners fit. This is a necessary projected-coverage gate only: projection can
shrink a tilted footprint, so a positive result does not prove contact height,
normal alignment, surface quality or collision freedom. No release-gap TCP
substitution or inferred support is admitted by this API.

The evaluator's `directed_quality_context(detection)` pins its atomically paired
observed-domain output and height samples. It rejects uncaptured or mismatched
acquisitions. A directed query specifies exact top-plane UV and an in-plane
direction; the quality kernel fits the contact height/normal without snapping
UV to a cell centre. It samples only cells intersecting the physical rectangle,
while full coverage separately includes the configured boundary margin.
Changing the fitted normal can change this sampling mask: a result is accepted
only after the mask stabilizes and the final fitted pose still passes full
observed coverage. Deadline or refinement-budget exhaustion issues no permission.
The refinement count is a compute bound, not a missing-depth allowance.

Receipts bind the complete observed-domain digest, immutable sample digest,
query/actual contact pose and effective runtime quality-policy digest. The
physical model's file hash alone does not cover detector runtime overrides.
Existing residual, normal, step, bimodality and coverage limits are reused;
there is no directed-specific relaxation or inferred surface filling. These
receipts certify the sampled contact quality only; freshness admission,
collision checks and whole-operation certification remain separate obligations.

With `publish_suction_top_domain` enabled, the detector also provides the
read-only `/luggage/evaluate_directed_suction_v2` service. It pins the currently
published immutable sampling context and admits only requests whose domain
digest, measured detection and generation agree. An optional expected effective
policy digest further pins the thresholds. The bounded batch contains at most
eight queries and at most eight refinements per query (resource bounds only).
The response echoes acquisition and policy/sample identities plus per-query
quality verdicts and actual contact transforms. Batch success means evaluation
completed coherently; individual `accepted` flags determine contact admission.
Stale/unavailable input or deadline returns no partial contact list. A new
invalid detection clears the available context; an in-flight batch keeps its
original pinned snapshot. Caller freshness and scene admission remain required.
Building the next sampling context must not clear the last published immutable
context before the replacement is complete. A valid frame swaps in its matching
samples before publication; an invalid frame explicitly clears availability.
The direct quality service still evaluates the current context. Initial frozen
retention can instead name an exact recently published domain digest. A separate
bounded handoff history retains original domains/samples (defaults:16 records,
64MiB,60s monotonic lifetime); reads/duplicates do not renew that lifetime. These
are transport resource bounds, not physical error or freshness tolerances.
Invalid publication or a changed instance/generation/model identity clears the
handoff history. Conflicting data for one acquisition invalidates it; missing or
evicted acquisitions refuse rather than borrowing current samples. Current
instance/policy and consumer acquisition-age checks still apply. Long-lived
issued-operation retention has its own ownership and cannot be evicted by this
short handoff cache.
Context capture cost is recorded as `suction_directed_context_ms`. This optional
service issues no robot, vacuum, scene or OCC writes and does not alter legacy
candidate acceptance.

## Acquisition-bound pickup view evidence

The same detector export additionally captures optional immutable camera inputs
for pre-pick observation recovery. `GetPickupViewEvidenceV2` at
`/luggage/get_pickup_view_evidence_v2` queries an explicitly named domain digest,
detection and generation from the existing short handoff owner. An explicit
frozen-observation binding instead reads only that task's retained acquisition;
an invalid or unavailable binding never falls back to the short handoff. It never reads
the latest CameraInfo/TF, polls diagnostic files, renews retention or substitutes
a different acquisition. Source revocation during payload copying refuses.

`PickupViewEvidenceV2` preserves integer acquisition time, actual optical frame,
lossless source depth samples in millimetres (16UC1/32FC1/64FC1), effective
rectified-pinhole intrinsics, actual acquisition-time world-from-optical matrix
and the consumed boolean instance region. `region_source` distinguishes a true
instance mask from a detection bbox; neither establishes unobserved face support.
The digest covers all metadata and image bytes. Zero/NaN depth remains unchanged.
This is not a generated CameraInfo calibration, suction permit or motion permit.

Per-view input bytes are capped at8MiB. The handoff history separately bounds
optional view retention (16MiB default resource allowance), dropping camera inputs
without evicting ordinary quality rows solely for camera pressure. Long-lived
frozen observation retention also owns the selected acquisition's immutable camera
inputs within its existing total byte/record/lifetime limits. Camera bytes cannot
evict ordinary quality rows solely to admit another optional image. Mandatory
quality retention can drop optional images first; the quality context's identity
and original binding remain unchanged. New camera publication cannot displace
these task-owned inputs. Retention replies report optional camera availability,
its reason and actual retained bytes. Reads and duplicate retention never refresh
expiry or reacquire a missing camera payload. Bound reads recheck binding and
current contact policy before and after copying. Missing metadata,
view eviction or failed view binding leaves ordinary quality checks unchanged.
Contradictory view bytes/metadata for an otherwise identical domain and quality
acquisition invalidate that acquisition's optional view only; matching ordinary
quality evidence remains retained. Existing domain/quality conflicts still revoke
the inconsistent quality handoff as before.
These are memory/transport limits, distinct from configurable extra-motion counts,
sensor accuracy or production latency targets. No depth filling, observation
motion, generic estimation/quality thresholds or hardware error bounds are
introduced by this interface. Active views require a separate decision-relevant
gap and complete robot motion validation.

Optional exact evaluator-input diagnostics stage a bounded frame ring. Successful
frozen-observation retention and successful explicit-domain pickup-view reads
pin the consumed domain's instance, generation and integer acquisition stamp.
The view read pins before downstream association can refuse, without creating
quality retention or granting a match. Failed/revoked view reads never pin.
Read-only detection queries do not spend capture slots. Retention and bound
view checks deduplicate the same stamp; they do not renew or select
a newer acquisition. Missing exact staged inputs or exhausted diagnostic capacity
are reported without substituting frames or changing ordinary retention,
quality or planning results. Diagnostic I/O failures remain evidence failures.

The detector also registers `/luggage/retain_suction_observation_v2` and
`/luggage/check_frozen_suction_contact_v2` when observed suction export is enabled.
Retention must match the exact current measured detection, domain and effective
policy. Its opaque retention identity binds request, observation, box/generation,
original world acquisition stamp, model, domain, sample and policy digests.
The owner copies sample buffers and the model. Subsequent camera publication
does not replace retained evidence. Read/duplicate retention does not renew it;
expiry, resource eviction, explicit revocation or an actual model/policy change
refuses subsequent checks. Resource defaults are 16 records / 64 MiB sampled
payload, metadata and optional selected camera inputs / 300 monotonic seconds,
exposed as detector parameters.
These are retention limits, not a calibrated physical freshness policy.

`/luggage/evaluate_frozen_suction_v2` evaluates directed candidate queries on
that exact retained context, with the same existing quality kernel and effective
policy. It never falls back to the current frame. A nonempty `expected_binding`
on retention checks only the existing token; it cannot recreate or renew an
expired/revoked record. Model and token liveness are checked after work too.
The existing current-frame quality service retains its original wire contract.

The existing current-box ID/generation callback clears the current quality
context and revokes retained evidence when identity changes or becomes invalid.
A repeat of the same identity does not revoke it. Retention carries an identity
epoch barrier across sample copying; a late result from an old identity cannot
be retained via the detector's current-context provider. Ordinary new camera
publication within the same identity does not mutate the frozen acquisition.

Actual contact checks compose the frozen acquisition box pose with the inverse
of the measured contact-from-box relation in the same measured body axes. They
keep that full pose, check the complete physical footprint plus existing margin
against directly observed support, and recompute the existing surface quality
over the cells intersected by the actual rectangle. They never refit the actual
pose, reuse the planned-grasp score or fill unknown cells. Signed plane-height
offset and normal difference are diagnostics only; no uncalibrated contact
height/angle tolerances are introduced. A positive result proves necessary
observed support/quality only. Actual seal, attachment identity/freshness,
preparation issuance, current scene and native trajectory admission remain
separate mandatory execution-owner gates.

`FrozenActualContactPort` checks typed response bindings, original acquisition
pose, actual geometry and the complete witness digest. A timeout leaves the
service request tracked until its real response; it does not permit a second
overlapping RPC. The detector registration and isolated RPC fixtures do not
by themselves prove adoption by the production preparation/execution owners.

The complete-operation planning client binds every response to the independently
provided domain, measured detection, physical model, exact query sequence and
acquisition stamp. It verifies each canonical quality receipt, proper contact
transform and requested UV/direction, then rechecks whole physical-footprint
support. It consumes only accepted individual results. Invalid or expired
batches yield no partial contacts; complete all-negative batches remain valid
evaluations. One outstanding late request prevents another backend submission.
The fitted contact pose determines one `T_box_contact` for pick and place;
normal-aligned pick references preserve that pose's orientation. The client
neither fits quality nor replaces the measured normal with a yaw-only pose.

## Canonical colour-aligned RGBD acquisition (PF-R9 g2)

The camera product is a **payload-identical RGBD set**. The preprocessor no
longer subscribes to, waits for, transforms, or publishes a camera point
cloud; `/luggage/preprocessed/camera/depth/points` is not a product.

One accepted acquisition contains:

1. colour image;
2. colour-aligned depth image in `16UC1` millimetres;
3. colour `CameraInfo`;
4. aligned-depth `CameraInfo` (its `K`/`P` describe the **colour** pixel
   grid);
5. preprocessor status.

An exact acquisition shares a stamp, pixel grid and truthful colour optical
frame across both images and their calibration products. A tolerance pair
keeps both original image stamps. Its geometry gate and the consumer's
exact join are separate checks, described [below](#the-snapshot-internal-and-the-published-topic-set).
Missing aligned depth blocks emission. Invalid dimensions, frame identity
or calibration block geometry.

The Fortress Ogre2 simulated RGBD camera reports the projection actually used
by its renderer, independently of the real D555 calibration. With the current
640x360, HFOV 1.56005 profile, pixel-index coordinates use
`fx=fy=320/tan(HFOV/2)`, `cx=319.5`, `cy=179.5`; both K and P describe this grid.
Rendering6 6.6.4 depth cameras ignore custom projection matrices, so copying
the hardware's off-centre K into SDF produces false geometry. The simulated K
remains within the existing 2% hardware-profile tolerance; hardware calibration
and fixed sensor transforms are unchanged. Changes to the backend must rerun
`scripts/placement_prior/check_depth_projection.py --output <new-directory>`:
all nine pixels on a native rendered tilted plane must agree with the expanded
camera configuration within 0.1 mm, and the previous hardware-K negative control
must fail. This isolated renderer gate does not replace live CameraInfo and
whole-scene acquisition verification.
The gate also loads the expanded camera through native sdformat's Camera DOM:
projection uses `p_fx/p_fy/p_cx/p_cy`, whereas intrinsics uses `fx/fy/cx/cy`.
Checking XML text alone misses ignored fields and silently selected defaults.

Backend bindings are configuration, never algorithm constants:

| Backend | Colour | Canonical depth | Optical frame |
|---|---|---|---|
| Gazebo | `/camera/color/image_raw` | `/camera/depth/image_raw` | configured common optical frame |
| D555 on Orin | `/camera/d555/color/image_raw` | `/camera/d555/aligned_depth_to_color/image_raw` | `d555_color_optical_frame` |
| D555 compressed site profile | `/camera/d555/color/image_raw/compressed` | `/camera/d555/aligned_depth_to_color/image_raw/compressed` (lossless PNG) | `d555_color_optical_frame` |

Use depth aligned to the colour grid. Reject unaligned D555 depth and
`/camera/d555/depth/color/points` as canonical RGB-D inputs. Transport-specific
decoders must preserve the acquisition stamp and optical frame.

## Payload ownership and copy semantics (PF-R9 g2)

The ROS callback hands an **opaque immutable payload reference** (owning the
source `array.array('B')` / source message) to the ROS-free frame
structures. Rules:

- The preprocessor treats a received payload as immutable.
- `RgbFrame.copy()`, `DepthFrame.copy()`, and `SyncedObservation.copy()`
  share the payload reference; they never copy pixel bytes.
- Algorithm code receives read-only NumPy views built from read-only
  `memoryview`s (`np.frombuffer`); `view.setflags(write=True)` must fail.
- Only the ROS adapter/node layer may unwrap a payload for republish; the
  output `Image` rewrites header/metadata and assigns the original
  `array.array('B')` to `out.data`.
- The no-copy path covers receive -> view construction -> ring-buffer
  insertion -> pairing -> observation construction and copy-out -> emit
  queue -> output field assignment -> `Publisher.publish` call. No
  full-frame `copy`/`astype`/`ascontiguousarray`/`tobytes`/`bytes` on that
  path for a valid canonical input. DDS/CDR serialization may still copy;
  the pipeline is not claimed to be loaned-message or end-to-end
  zero-copy.
- Payload lifetime extends through `Publisher.publish()` return. Generated
  masks, instance maps, sparse results, and post-join working sets are new
  products outside this identity requirement.

The compressed D555 site profile requires full-frame conversion. The vendor
driver remains raw-only because compressed image_transport crashed on the
site D555. A bounded backend adapter encodes colour once as JPEG and aligned
`16UC1` depth once as lossless PNG. The receiving preprocessor decodes each
accepted transport message exactly once, then uses the same bounded rings and
shared core as raw simulation. Decode necessarily materializes an image and
raw ROS republish may serialize it again; therefore the raw-input
payload-identity claim does not apply to compressed input. No downstream node
may decode the compressed source again or subscribe around the preprocessor.

`SyncedObservation` remains the preprocessor's **internal** copy-out object.
It is not a ROS message and not a cross-process API. The node publishes a
synchronised set of standard messages (`Image`, `CameraInfo`) plus a JSON
status string. The preprocessor does: view construction, buffering,
pairing, frame validation, motion gating, and payload-identical republish.
It does **not** run detection, RANSAC, planning, or point-cloud transport.
It does **not** subscribe `/luggage/current_box`. Task epoch (spawn id +
generation) is latched by the segmenter, filter, and detector nodes, not by
the camera pairer. Single-stream adapters (depth metre-to-millimetre) stay
upstream of it.

The D555 adapter maps device acquisition stamps into host ROS time; it must
not replace them with callback receipt `now()`. Equal device stamps map to
equal host stamps, acquisition intervals are preserved, offset correction is
bounded, and a device-clock rollback starts a new warm-up epoch. Per-frame
mapping evidence carries `device_stamp_ns`, `mapped_host_stamp_ns`,
`receipt_host_stamp_ns`, epoch, and quality on `/clock_sync/d555`. Canonical
images are withheld while mapping quality is warming. Receipt time remains a
diagnostic only and is never a geometry/TF stamp.

An upstream restamper groups colour and aligned depth by **identical** device
stamp and allocates one host stamp per group. It must not pair the two streams
through a slop window: doing so hides a real synchronisation fault from the
preprocessor, which can then no longer distinguish one exposure from two. An
unmatched side expires and is counted (`unpaired_color` / `unpaired_depth`).

## Sensor registry

Frames, rates, and units as actually produced in this workspace. Trust this
table over message headers where the two disagree.

| Stream | Topic | Type | Header frame | Data really in | Rate | Units |
|---|---|---|---|---|---|---|
| Colour (sim) | `/camera/color/image_raw` | `Image` | `camera_depth_optical_frame` | optical | 30 Hz | RGB8 |
| Depth (gz native) | `/camera/depth/image_meters` | `Image` | `camera_depth_optical_frame` | optical | 30 Hz | 32FC1 metres, misses are `inf` |
| Depth (D435-like) | `/camera/depth/image_raw` | `Image` | `camera_depth_optical_frame` | optical | 30 Hz | 16UC1 millimetres |
| Camera info | `/camera/depth/camera_info` | `CameraInfo` | `camera_depth_optical_frame` | optical | 30 Hz | pixels |
| D555 colour transport | `/camera/d555/color/image_raw/compressed` | `CompressedImage` | `d555_color_optical_frame` | optical | 15 Hz | JPEG RGB |
| D555 aligned depth transport | `/camera/d555/aligned_depth_to_color/image_raw/compressed` | `CompressedImage` | `d555_color_optical_frame` | optical | 15 Hz | lossless 16UC1 PNG, millimetres |
| Camera points (legacy, unconsumed) | `/camera/depth/points` | `PointCloud2` | `camera_depth_optical_frame` (wrong) | **`camera_link`** (+X forward) | 30 Hz | metres, misses are `inf` |
| Cargo points | `/luggage/semantic/cargo_points` | `PointCloud2` | declared by producer | declared by producer | on demand | metres |
| Untracked cargo points | `/luggage/semantic/cargo_points_untracked` | `PointCloud2` | declared by producer | camera optical | on demand | metres |
| Lidar | `/livox/lidar` | `PointCloud2` or Livox `CustomMsg` | `livox_frame` | sensor | ~10 Hz | metres, per-point time |
| Lidar IMU | `/livox/imu` | `Imu` | `livox_frame` | sensor | 200 Hz | gyro rad/s, **accel in g** |
| Joints | `/joint_states` | `JointState` | n/a | n/a | 50 Hz | rad |

The D555 compressed rows describe the legacy JPEG/PNG profile. For recording
on Orin, select one representation for the pair of depth and LiDAR streams.
Both profiles record native RGB and the colour and aligned-depth CameraInfo
messages. The [recording guide](../../deployment_ws/README.md#录制和回灌)
lists the full topic sets.

| Attach preset | Aligned depth | LiDAR |
|---|---|---|
| `native` | `/camera/d555/aligned_depth_to_color/image_raw` (Image) | `/livox/lidar` (PointCloud2) |
| `raw` | `/camera/d555/aligned_depth_to_color/image_raw/zstd` (CompressedImage) | `/livox/lidar/zstd` (CompressedImage) |

Four details affect how readers interpret the registry.

1. **gz Fortress `rgbd_camera` is self-inconsistent.** Images and `camera_info`
   follow the optical convention and are labelled correctly, but `points` are
   published in the sensor (`camera_link`, +X forward) axes while carrying the
   optical `frame_id`. `gz_frame_id` relabels every topic at once, so it cannot
   be "fixed" in the xacro without breaking the image labels. This is the
   historical reason the transported camera cloud was removed from the
   pipeline. Gazebo provides co-stamped colour and depth images for local
   deprojection. See the [RGB-D migration plan](../archive/plans/platform_free_perception/pf_r9_g2_payload_depth_primary_execution.md).
2. **Far-plane misses arrive as `inf`, not NaN.** `read_points(skip_nans=True)`
   does not remove them and downstream RANSAC/PCA silently produces `nan`.
   Filter with `np.isfinite(pts).all(axis=1)`.
3. **Livox acceleration is in g**, while `sensor_msgs/Imu` is defined in m/s^2.
   Convert by 9.80665 at ingestion. Static z reading near 1.0 instead of 9.8
   means the conversion is missing.
4. **`/luggage/semantic/cargo_points` is the pickup track**, not interior
   occupancy. `CargoInstanceTracker` rejects clutter beyond 0.15 m, republishes
   `hold_track` on misses, and goes `frozen_empty` after `ClearCurrentBox`.
   Cargo-map integrate consumes `/luggage/semantic/cargo_points_untracked`
   (label-filtered, pre-tracker; default off except when the cargo map is
   launched).

Mid-360 URDF publishes `livox_frame` and `livox_imu_frame` (measured
optical seat and handbook IMU offset in
[mid360_origin.xacro](../../src/luggage_description/config/mid360_origin.xacro)).
Simulation publishes a Fortress `gpu_lidar` raster on `/livox/lidar` (no
per-point times, no `/livox/imu`). Real hardware still uses
`mid360.launch.py`. The preprocessor must not attach lidar to a snapshot
until deskew exists (`enable_lidar_output` stays false).

## Per-stream structures

Each sensor keeps its own timeline. Do not force different rates into one
"universal frame" struct at ingestion.

```python
RgbFrame:    stamp, frame_id, payload, view(), encoding
DepthFrame:  stamp, frame_id, payload, view(), units, encoding
LidarScan:   stamp_start, stamp_end, frame_id, points, point_times, imu_window
PoseSample:  stamp, joint_names, positions
```

Mandatory: every struct carries its own `stamp`. `RgbFrame`/`DepthFrame`
carry an **opaque immutable payload reference** plus a read-only view
constructor (§Payload ownership); they do not own writable pixel arrays.
`DepthFrame` carries `units` explicitly because both millimetre and metre
variants exist on this robot. `LidarScan` carries per-point times because a
scan is not an instant; see
[motion_compensation.md](motion_compensation.md).

## The snapshot (internal) and the published topic set

Pairing produces one immutable object **inside** the preprocessor:

```python
SyncedObservation:
    primary_stamp      # the clock this observation is dated by (RGB)
    primary_source     # "camera" on the pickup path
    rgb                # RgbFrame or None
    depth              # DepthFrame or None (aligned, mandatory gate)
    color_info         # calibration for the colour image
    depth_info         # calibration for aligned depth
    lidar_points       # None in the Orin pickup profile
    frame_id           # truthful colour optical frame of the acquisition
    lidar_dt           # abs(t_lidar - primary_stamp), seconds
    motion_score       # end-effector translation / rotation over the window
    flags              # rgb_ok, depth_ok, lidar_ok, deskewed, stale,
                       # motion_too_large, geometry_ok, paired_exact,
                       # info_aliased
```

The ROS node delivers each product under **its own** acquisition stamp.
For raw images it assigns the original payloads to the output `Image` fields.
An exact set shares `primary_stamp`. Never overwrite a stamp to make two
exposures look like one.

The names below are public topics in the split process graph. In the
[composed profile](pickup_recording.md#local-delivery), the four camera
products can stay inside the process.

| Topic | Type |
|---|---|
| `/luggage/preprocessed/camera/color/image` | `sensor_msgs/Image` |
| `/luggage/preprocessed/camera/color/camera_info` | `sensor_msgs/CameraInfo` |
| `/luggage/preprocessed/camera/depth/image` | `sensor_msgs/Image` |
| `/luggage/preprocessed/camera/depth/camera_info` | `sensor_msgs/CameraInfo` |
| `/luggage/preprocessed/status` | `std_msgs/String` (JSON) |

Rules:

- A missing stream is `None` plus a false flag. Never an empty array, never a
  zero-filled image. Silently substituting empty data turns a sensor dropout
  into a confident wrong answer. An acquisition without aligned depth is not
  emitted (mandatory pair gate, PF-R9 g2).
- `paired_exact` is co-stamp identity (`depth_ns == rgb_ns`), not geometry
  usability. When a profile keeps a non-zero `camera_pair_tolerance_sec` and
  colour is paired with a nearby depth frame, the set is published with
  `paired_exact=false`, both original stamps, and a `tolerance_pairs` count.
  `geometry_ok` additionally requires the motion gate to accept and
  `depth_dt` within `camera_geometry_max_depth_dt_sec` (default 5 ms; 0.0
  means exact-stamp geometry only). A consumer's exact join still will not
  match a non-exact pair. Relabelling such a pair to a single stamp is a
  defect. Each product's `CameraInfo` is selected and published against
  **that product's** stamp (colour info on `rgb_stamp`, depth info on
  `depth_stamp`), not against the RGB clock for both.
- A `CameraInfo` slot is never filled from the other product. A backend that
  publishes only one info (the Gazebo `rgbd_camera`) declares
  `camera_info_shared: true`, and the resulting observation reports
  `info_aliased`; otherwise a missing colour or depth info fails closed with
  `missing_color_camera_info` / `missing_depth_camera_info`. Calibration is
  bounded by age against the image it describes, not by stamp equality:
  RealSense latches `CameraInfo`, so requiring equal stamps would reject
  nearly every frame.
- Independent algorithm nodes subscribe to the subset of **preprocessed**
  topics they need. They must not subscribe to raw D435 / Mid-360 / joints
  in order to invent their own alignment.
- A single-input consumer may cache the latest preprocessed message and reject
  it by age against `primary_stamp`.
- A multi-input consumer may **exact-join** already synchronised outputs
  (identical stamps). Tolerance-based pairing belongs only in the preprocessor.
  Consumers retrieve the depth selected for an accepted acquisition by exact
  stamp; they never run a second nearest-neighbour search.
- The acquisition key is the original integer `(sec, nanosec)` pair.
  `SyncedObservation.stamp_key` identifies RGB and `depth_stamp_key`
  identifies aligned depth. Queued status describes the same observation as
  its images. Segmenter TF, masks, overlay and YOLO carry the RGB key.
  The semantic cloud uses the joined depth key. The detector keeps that key
  through world-frame output and window selection. Float seconds remain for
  timing calculations, diagnostics and legacy inputs without a header key.

## Master clock and pairing

Each path uses the acquisition clock of its input sensor.

| Consumer | Primary source | Secondary handling |
|---|---|---|
| Pick detection | RGB and aligned depth | Validate the camera pair, calibration and motion. No LiDAR scan is required. |
| Default LiDAR OCC | scan and available point times | Resolve transforms, motion and robot/payload masking before integration. No YOLO request is required. |
| Optional RGB-D OCC | depth and matching calibration | Apply optical admission and masking independently of the pickup track. |

In the [Orin camera profile](../../src/luggage_perception/config/preprocessor_d555_orin.yaml)
the pairing tolerance is 50 ms, the wait deadline is 150 ms and the maximum
geometry time difference is 5 ms. Each limit controls a different decision.
None permits replacing a selected pickup image with a neighbouring frame.

## Buffering

Camera acquisition buffers and every downstream exact-join buffer introduced
or touched by the PF-R9 g2 change are fixed at **15 entries / 1.0 second**
on the canonical camera stream clock:

- insertion by exact integer `(sec, nanosec)` stamp — payload identity is
  the integer stamp, never float equality;
- an identical stream/stamp replaces its index entry without occupancy
  growth;
- capacity eviction removes the oldest stamp first (`evicted_capacity`
  counter); horizon eviction removes entries older than
  `newest_camera_stamp - 1.0` (`evicted_horizon` counter);
- camera eviction uses the **camera clock only**: joint, IMU, lidar,
  wall-clock time, and a paused bag must not age camera payloads;
- index entries and copied frame wrappers share the original payload; they
  never duplicate its bytes. A 15-acquisition ceiling bounds payload bytes
  (23.0 MB at 640x480, 17.3 MB at 640x360) apart from a bounded tail held
  by in-flight callbacks and the four-deep emit queue.

**Rollback epoch**: a backward time jump beyond `rollback_sec` clears all
camera, accepted-acquisition, downstream exact-join, and pending-output
indexes, increments a local `camera_epoch`, and increments a rollback
counter. The epoch is a local reset/diagnostic domain; it does not cross
DDS because the standard image messages do not carry it. On rollback every
participating node clears its join buffers and pending output before
accepting the new timeline.

Other streams keep their own bounded rings:

| Stream | Retain | Reason |
|---|---|---|
| RGB / aligned depth / camera infos | 15 frames / 1.0 s | fixed PF-R9 g2 camera contract |
| Lidar scans | 2-4 scans (~200-400 ms) | one scan back plus margin |
| Lidar IMU | 0.5-1 s | attitude interpolation between joint samples |
| `joint_states` | 0.5-1 s | pose trajectory for per-point compensation |

Do not use `queue_size`/`depth` of 100 as a substitute for a ring buffer: it
delays rather than drops, and stale data then looks fresh.

Freshness is a snapshot property. Multi-sensor alignment is not re-implemented
per consumer. A single-input consumer may still reject a cached preprocessed
message that is older than its own deadline; that is an age check on
`primary_stamp`, not a second pairing loop.

Segmenter ingest is not a second pairer. It binds the latest `current_box`
epoch onto an already stamp-joined preprocessed RGB frame
(`SegmenterIngest.assemble`). Filter and detector keep their own epoch reset
from the same topic; mask `sensor_msgs/Image` cannot carry generation.

## Bounded measured-estimate scheduling

The detector retains one pending measured cargo/depth pair when a newer pair
contains only continuity (`hold_track`) for the same explicit box ID and
generation. Retention requires a single cargo target on the measured pair, no
multiple-cargo ambiguity on the incoming pair, current task identity, and the
existing acquisition-age limit (including rejection of future timestamps).
New measurements, rejected/unknown evidence, changed identity and age expiry
restore latest-only replacement. The queue remains one pending plus one in
flight. This scheduling preference does not authorize a pick: normal exact-stamp
support fitting, five-fit stability, current-generation and freshness checks
still run; DetectLuggage still selects the latest produced frame.

## Joint-operation carried-payload self-filter barrier

The explicit joint-operation simulation starts unloaded and requires the native
observer self-mask to acknowledge `/luggage/observation/set_payload_mask` before
vacuum physical effects. The vacuum owner initializes NONE; before attach or
release it obtains a PENDING acknowledgement. PENDING drops entire clouds,
including their free-space rays. Only a successful confirmed measured attachment
may switch to ATTACHED, using its frozen conservative box in
`suction_contact_frame`; successful physical release switches to NONE. A failed
measurement or acknowledgement leaves PENDING and execution holds. Acknowledgement
failure must not turn a physically held vacuum state into an unloaded report.

The self-mask retains 64 acquisition-time state boundaries. Each cloud uses its
own timestamp, the associated attachment interval and exact-stamp tool TF. Late
clouds preceding release therefore still use their attached shape. Clouds older
than retained history, missing TF, or unresolved transitions are refused.
Robot URDF shape filtering and its source-derived range-error padding remain
on the robot only. A carried box removes returns inside its safety envelope
expanded on every face by `operation_payload_mask_padding_m` (currently
0.040 m). Each removal discards the whole ray. Existing O evidence is never erased by this
filter, and released cargo is no longer excluded. This is sensor self-return
rejection, not obstacle identity association or permission to move through an
obstacle. A return within the physical load's uncertainty envelope is inherently
ambiguous; it cannot independently detect another object contacting that load.
The launch manifest records this policy. Legacy routes leave this opt-in barrier
disabled. Restarting either owner while carrying requires explicit recovery;
unloaded initialization is only valid for the fresh unloaded joint-operation
simulation startup, not arbitrary hardware recovery.

### Acquisition-time TF arrival buffering

The shared native self-mask may retain a cloud while its exact acquisition-time
TF arrives. Each sensor has a separate FIFO; a missing LiDAR transform cannot
block camera processing. Readiness requires every robot collision-body transform
and the active payload tool transform. The original shape filter resolves them
again before publishing. Original stamps, fields, points, payload-history lookup
and whole-ray removal remain unchanged; there is no latest-TF substitution.

The node's ROS parameters bound scheduling and memory: `tf_wait_timeout_s=0.2`,
`tf_poll_period_s=0.01`, `tf_queue_size=8` and
`tf_queue_max_bytes=16777216`, with count and data-byte bounds per sensor.
These are resource limits, not spatial uncertainty or observation-age allowances.
The initial wait budget spans four observed 50 ms TF publication intervals;
production latency tuning requires measurement. Expiry uses monotonic time and
discards the original cloud with `TF_WAIT_TIMEOUT`; count/byte overflow uses
`TF_QUEUE_FULL` or `TF_QUEUE_BYTE_LIMIT`. Expired clouds cannot revive when TF
later arrives. Per-cloud status retains sensor, acquisition stamp, reason and
`tf_wait_ms`. PENDING at acquisition remains a refusal, even if attachment is
confirmed before the queued message is processed. Timer, queue and payload
history access run in the serialized node executor.

## OCC source modes and depth cadence

Complete-operation production supports `rgbd`, `lidar`, `rgbd_lidar` for either
map owner. The default joint-operation profile selects `lidar`. A custom profile that omits `operation_o_sources` still hits the launch builtin `rgbd_lidar`. Hardware joint-operation packing uses LiDAR occupancy unless the caller passes another `map_sources` value. The historical launch argument `operation_o_sources` and runner
`--observation-sources` select OCC inputs only; RGB-D grasp perception remains
available in Livox-only mode. Unselected owner subscriptions are disabled.
With `lidar` selected the depth adapter is not started: the map reads no depth
rays, and the self-mask executor is single-threaded, so a depth cloud ahead of a
lidar cloud would only delay the map.
Each modality retains its own acquisition frame/stamp/ray origin and receipt.

Depth conversion is triggered by completion of an exact image/CameraInfo pair,
not a 0.2-second polling timer. Storage is bounded to eight messages per input;
the newest unconsumed complete pair is converted once. Diagnostic measured rays
on `/luggage/observation/optical_points_measured` are separate from stationary
admission and are never subscribed by a map owner. The admitted stream still
passes acquisition-time full-body/payload self masking. Motion refusal does not
mean conversion failure; conversion, admission and integration rates are separate.

## Local pickup transport

`pickup_in_process:=true` keeps pairing in sensor_preprocessor. Each paired
product retains its original acquisition stamp and frame. The segmenter,
point filter and detector receive read-only message references via bounded
KEEP_LAST mailboxes on their own callback groups. These links do not create
DDS readers. Raw sensor recording and the detector's local Pick records
work with mirrors disabled. Set `pickup_compatibility_outputs:=true` when
a reader needs the intermediate topics, for example a recorder collecting
masks, optical mapping or simulation capture. The mirrors do not feed back
into pickup.
The LiDAR map has a separate owner and does not depend on pickup requests.
