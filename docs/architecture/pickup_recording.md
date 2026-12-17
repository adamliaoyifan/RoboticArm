# Pickup and recording

This contract covers RGB-D pickup, LiDAR occupancy and recording on the
perception host. The [revision table](../status/perception_recording_20261212.md)
identifies which optional features are available together. The deployment
entry point alone does not determine the active profile.

## Host responsibilities

| Owner | Responsibility | Data needed by other owners |
|---|---|---|
| Camera host | Acquire D555 images and both calibrations, map device time, pair RGB-D and evaluate suction contacts | A correlated observation, geometry, validity and ranked contact poses |
| Map owner | Integrate admitted scans, maintain map versions and answer queries | Receipts, validity and requested map data |
| Planning and execution host | Supply task identity, transforms, joints and payload state. Select and certify the motion | Observation requests and operation state |

Run one driver per device and one writer per map. In the two-host LiDAR
profile, `--with-map` puts the observer on Orin. The planning launch uses
`map_owner:=external start_d555:=false start_perception:=false`. Loss of the
external owner must fail the query. With a map on the planning host, the
sensor inputs must reach that host. Bandwidth expectations differ accordingly.

Ordinary remote pickup requests use the result interface. Keep RGB, depth,
intermediate masks, overlays, semantic clouds and the local record on the
perception host. A debug reader can cause DDS to send these payloads across
hosts. Verify the live graph and link traffic before claiming a bandwidth saving.

## Effective contact identity

`luggage_description.pickup_profile` reads the device YAML and resolves the
scene before any candidate is issued. The original dynamic gates are 20°
tilt, 15° deviation and 0.70 connected fraction. `pickup_policy:=strict`
uses the device values (8°, 5°, 0.90 on the shipped device). A region only
selects a box. Both `g4` and `g10` require `preview_suction_file`. G4 reads
the peak limit alone. G10 also applies the measured foam switch. The hardware
preview requires plan-only launch. Simulation keeps simulated sensor frames.

Pass the following launch settings to `sim_world` with the joint operation
profile, `hardware_pick` with `plan_only:=true`, `orin_mapping` or
`pick_observe`. With neither argument the dynamic detector uses 6 mm.
A standalone Prepare takes the same ROS parameters.

```bash
pickup_policy:=g10 preview_suction_file:="$PWD/deployment_ws/config/g10_suction.yaml"
```

The startup `pickup_profile` JSON and packing launch receipt separate raw
`source_sha256` and `suction_sha256` from `contact_model_hash`. The versioned
effective digest covers typed values, including the null peak limit and foam
switch. Candidates, support domains, directed quality and Prepare compare this
digest. File copies with the same values remain compatible. The measurement
digest additionally binds the camera profile. Livox retains its independent
map dependencies. Restart detection and planning together after changing
policy or restoring a matching installation. Discard old acquisition caches.

## Request and acquisition identity

| `pickup_mode` | Inference | Detector behavior |
|---|---|---|
| `continuous` | Runs as frames arrive, subject to configured limits | Existing detector service and frame history |
| `request` | Continues while idle | An admitted request waits for a fresh observation |
| `event` | The resident model runs within an admitted request window | Several frames may be evaluated before success or timeout |

For the two request modes, the detector owns one active window. The
`ObservePickup` action at `/luggage_detector/observe_pickup` accepts a stable
`request_id`. An identical retry joins the active request or retrieves the
retained result while its identity is valid. Reusing the ID with changed
arguments returns `REQUEST_ID_CONFLICT`. An unrelated concurrent request
returns `BUSY`. The compatibility service `/luggage_detector/detect_luggage`
generates a new ID per call. Use the detector's `pickup_observation` log to
correlate a service request with the local files.

The detector binds the window to `instance_id`, `generation` and
`camera_epoch`. Acquisition stamps must be newer than both the request's
lower bound and the ROS clock at admission. A changed identity invalidates
the window. The local `/luggage/pickup_window` signal uses a monotonic
deadline, which only has meaning on the perception host. Use mapped ROS
acquisition time for image matching. Never compare a remote machine's
monotonic clock with that deadline.

The camera preprocessor selects the pair once. Preserve its integer RGB
and aligned-depth keys, camera frames and calibration. Masks and detections
carry the RGB key. The semantic cloud carries the depth key. The detector
requires an exact join. A successful observation adds an `observation_id`
and retains both stamps. See the [camera pairing rules](sensor_data_pipeline.md#master-clock-and-pairing).

## Local delivery

`pickup_in_process:=true` keeps four ROS node identities in one process.
The preprocessor, segmenter, point filter and detector exchange read-only
message references through bounded queues. Restart the composed process
if a stage fails. Camera acquisition and LiDAR integration remain independent
of the YOLO request window.

The eight intermediate products are the two images, two camera calibrations,
semantic mask, instance mask, YOLO detections and cargo cloud. Set
`pickup_compatibility_outputs:=true` when an external reader needs these
products, for example simulation capture or optical mapping. Keep mirrors
out of the internal path. Raw recording and local Pick records work with
these mirrors disabled. Overlay publication has a separate switch.

## Local Pick record

The local writer receives messages before the bounded delivery queues.
It keeps references in memory and pins the messages matching the accepted
request. A worker serializes CDRs, hashes each payload and publishes
`manifest.json` last. Recording cannot supply a detector input or authorize
motion. The observation response can arrive before the files are ready.

1. Resolve the request directory by SHA-256 of the request ID under its
   run directory. Verify the request ID, optional observation ID and file hashes.
2. Require `success=true` and `status=saved` for a complete success case.
   Ambiguous, stale, missing or damaged data must remain visible. Never use the
   nearest image from a bag to fill an exact record.
3. Read the eight selected products and the complete `DetectedLuggage`
   response. The manifest includes the top surface and ranked contact poses
   in the returned frame. A valid `SuctionTopDomainV2` is saved when available.
   The planner owns the eventual choice and the executed trajectory.
4. For a failed request, retain available sensor context for two seconds
   before and after termination. Exclude results from previous requests.
   Report missing channels or a shortened window. This diagnostic interval
   is independent of the emergency-stop recorder.

Each run has a single writer. The current limits are 256 MiB of retained
messages, 4 GiB of CDRs and 256 request IDs per directory. Budget exhaustion
can reject a request for recording or leave an incomplete manifest. Check
the recorder's status separately from the detector's success.

## Simulation capture

The production simulation enables local records in `pickup_records/` when
the profile selects in-process event pickup and the operator requests
`--capture-suction-inputs`. The frozen capture configuration declares this
requirement. Keep the launch and recorder on the same filesystem.

The offline audit joins the driver's selected top domain to one successful
local record by instance, generation and acquisition time. It checks the
domain digest, payload hashes, serialized timestamps and mirrored depth,
calibration, masks and cloud. Local RGB must be exact. A passive RGB gap
stays visible in the driver window. If both copies have that timestamp,
they must agree. A nearby image cannot replace a missing local record.

Older passive-only recordings retain their original RGB policy. Their
completeness flag covers fewer integrity checks. For example, the legacy
audit can accept a cloud row whose payload file is missing.

## Continuous and triggered bags

| Purpose | Trigger | Scope |
|---|---|---|
| Continuous bag | Operator starts and stops recording | Selected sensor streams and context across time |
| Emergency-stop bag | Rising emergency-stop bit on `/elfin/robot_fault` | Selected streams from 10 s before to 2 s after the edge, limited by available history |
| Local Pick record | Admitted pickup observation terminates | Exact success inputs and result, or bounded failure context |

Keep sensor streams available for recording while YOLO is idle. A topic
selection only requests subscriptions. It cannot enable a disabled upstream
publisher. In particular, the `pick` bag preset requests extra semantic
topics. The detector writes its local record independently of the bag preset.

For replay, select a single representation of each sensor and restore its
message type, original stamp, optical frame and units. The deployed Zstd
payloads use `sensor_msgs/msg/CompressedImage` for both depth and LiDAR.
They require the matching decoders. MCAP and SQLite3 choose the bag
container independently. Preserve both camera calibrations, joint and
transform history, clock mapping and task context for the replay workload.
Rerunning inference also requires matching model weights and configuration.

Message counts provide a presence check. Use source sequence numbers or
acquisition times to identify gaps. An accepted gap in a continuous bag
does not make an absent decision frame reproducible.

## Replaying measurements across frames

A single acquisition identifies the top and the ranked contacts. Reproducing
the full box also requires the preceding platform samples and stationary
body measurements. The detector can retain extents beyond its last five
samples. In a diagnostic run, set `ELFIN_SUPPORT_CAPTURE` to a fresh
directory. The detector adds up to 1024 measurement rows to
`body_history.jsonl` alongside the support examples. Each row holds the
acquisition and window stamps, identity, support samples, input center in
the named frame, yaw and dimensions before accumulation. An existing
history file or a full recording produces a warning. Check coverage through
the selected stamp before claiming exact replay.
