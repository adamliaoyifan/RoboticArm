# Compare Orin perception evidence

Run the probe from the workspace root. It reads files offline and creates no ROS
nodes. Give each report a new path. Keep the raw files alongside the report.

```bash
source scripts/setup/env.sh
probe=scripts/production/orin_perception_probe.py
/usr/bin/python3 "$probe" inventory RUN --model-assets model_assets.json --output inventory.json
/usr/bin/python3 "$probe" compare baseline.jsonl candidate.jsonl --output latency.json
/usr/bin/python3 "$probe" traffic capture.json packets.jsonl --output traffic.json
```

## Three-box inventory

Use the workspace install that can decode the retained messages. Supply the
original model asset hash manifest. Use `--allow-priors` only for a run whose
recorded LiDAR audit used that option. The report preserves the source revision,
launch seeds and hashes, verifies the selected depth and exact RGB context,
checks each retained history CDR, joins serial detect responses to selected
domains, and repeats the LiDAR audit. Driver record intervals can include cached
results. They cannot establish request-to-fresh-result latency.

## Observation events

Export one terminal row per request, including failures. Give corresponding
replay windows the same `pair_id` or use identical request IDs. Preserve the
original request and observation IDs on each side. A warm row looks like this.

```json
{"request_id":"r1","observation_id":"o1","success":true,"reason":"ok","started_ns":100000,"finished_ns":2100000,"instance_id":"box1","generation":2,"camera_epoch":1,"source_lower_bound_ns":900,"rgb_stamp_ns":901,"depth_stamp_ns":902,"inference_count":2}
```

Use integer nanoseconds. Start and finish share a monotonic clock. Both camera
stamps must exceed the common acquisition bound in the source clock. Report
`phase: "cold"` separately. Optional `compute_ns` and `client_elapsed_ns` take
durations. Missing values have zero samples and null percentiles.

The latency check requires exactly 100 warm pairs with matching box, generation,
epoch and lower bound. It lists changed source stamps separately and reports
linearly interpolated p50 and p95 over eligible pairs. Both must stay at or below
105% of the supplied baseline. Missing, failed, stale or duplicate observations
make the comparison `not_evaluated`. The caller must retain matching device,
power, thermal state, weights, QoS, RMW and input hashes, plus the alternating
10 batches of 10. The probe checks the event files only.

## Passive RTPS traffic

Use a separate passive capture per link. Provide an endpoint map from writer
GUID to topic, capture coverage, loss counters and ordered half-open windows.
Use the same clock for packets and windows. Mark a debug-reader window with
`positive_control_topic` to require an observed sample.

```json
{"link":"planning","complete":true,"dropped_packets":0,"start_ns":0,"end_ns":300,"writers":{"GUID1":"/image"},"windows":[{"name":"debug","start_ns":0,"end_ns":100,"positive_control_topic":"/image"},{"name":"ordinary","start_ns":100,"end_ns":300}]}
```

Supply the decoded export in time order. The decoder must separate discovery
(including built-in discovery writers) and control, split grouped DATA_FRAG
fragments, and assign bytes exactly once. For known retries of packets before
the capture, set `retransmission` to true.

```jsonl
{"stamp_ns":10,"kind":"DISCOVERY","bytes":20}
{"stamp_ns":35,"kind":"DATA_FRAG","writer_guid":"GUID1","sequence":1,"fragment":1,"bytes":400}
{"stamp_ns":45,"kind":"DATA_FRAG","writer_guid":"GUID1","sequence":1,"fragment":2,"bytes":200}
{"stamp_ns":55,"kind":"DATA","writer_guid":"GUID1","sequence":2,"bytes":90}
{"stamp_ns":120,"kind":"CONTROL","bytes":30}
```

A sample counts once per writer and sequence in a window with new payload.
Repeated sequence and fragment keys count as retransmitted bytes across
windows. Unknown writers, an incomplete capture, packet loss or a failed
positive control yield `not_evaluated`. The report covers decoded RTPS bytes.
Keep NIC counters, CPU/GPU and inference telemetry separately for the same
windows. A complete export alone cannot certify idle behavior.
