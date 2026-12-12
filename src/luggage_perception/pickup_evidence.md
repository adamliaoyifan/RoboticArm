# Request-scoped pickup evidence

Use one local directory per run and one writer per directory. A detector that
enables `pickup_evidence_dir` creates a `PickupEvidence` owner for that path.
Leave the parameter empty to disable recording. The owner receives existing
callback references. It creates no subscribers and never supplies an online
observation.

Call `begin(request_id, **metadata)` once at admission. Feed immutable ROS
messages to `note(topic, msg)`. The default required channels are `rgb`,
`depth`, `rgb_info`, `depth_info`, `mask`, `instance_mask`, `cloud` and
`detections`. Select the required channels for the active sensor profile at
construction. Other channels such as TF and joints are retained in failure
windows when provided. Pass JSON metadata only, including instance, generation
and epoch. A rejected duplicate or over-limit request returns false.

On a terminal result call `end(request_id, success=..., reason=...,
observation_id=..., rgb_stamp_ns=..., depth_stamp_ns=..., selected=...)`.
The selected mapping supplies the actual consumed ROS messages. Otherwise
the owner requires one exact match per required channel since admission.
RGB and RGB calibration use the RGB stamp. Other camera outputs use the
aligned depth stamp. Optional `suction_capture` pins the detector's existing
staged evaluator input by instance, generation and depth stamp. Failures
preserve arrivals within two seconds before and after the terminal event
on the local monotonic clock. Missing channels, incomplete windows and
write errors appear in the manifest or the owner's `errors` dictionary.
The in-process launcher also retains `input_rgb` and `input_depth` before
decoding and pairing when recording is enabled. These failure-only channels
can isolate a missing sensor even if the preprocessor emits no pair.
Older acquisitions and late arrivals remain available for context and are
marked `not_received_during_request` if no fresh sample reached that stage.

The worker writes serialized CDRs and publishes each manifest last. Call
`flush(timeout=5.0)` outside callbacks to wait for pending writes. Check the
return value and `errors`. `close()` returns immediately and marks any truncated
failure window incomplete. Flush before process exit. The default budgets are
256 MiB of retained ROS messages, 4 GiB of CDR files and 256 request IDs per
root. The oldest unpinned message goes first under memory pressure. Disk
pressure records a missing item and keeps existing cases. These budgets do
not change frozen observation retention.

After sourcing the workspace, look up an exact request on the capture host.

```bash
/usr/bin/python3 -m luggage_perception.pickup_evidence_store ROOT REQUEST_ID --observation-id OBSERVATION_ID
```

The optional observation ID must match. The reader verifies each CDR digest
and returns its directory and replay metadata. `revoke(root, request_id)`
prevents later lookup. An optional `expires_at_ns` metadata field takes Unix
nanoseconds. Unavailable, expired and revoked IDs never select another case.
