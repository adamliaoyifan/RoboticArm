# Live interface review — 2026-11-27

- reviewer: codex-prefilter-impl / gpt-6
- product_revision: 6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd
- plan_revision: 44596440bf00bef58232c8f0c57556c11317a378
- method: Read-only isolated source, current freeze/case/report bytes, five G7 small summaries and compressed-file stat; no native, live, large historical replay or benchmark.
- identities: `live_interface_review.json` records exact consumed source/summary hashes.

## Finding M1 — fixed metrics cap does not establish 12-hour coverage

`scripts/production/runtime_metrics.py:18` fixes `MetricsWriter` to **4 GiB
uncompressed UTF-8 JSON**. `main()` constructs it without an override. The
existing CLI, profile and case/campaign disk limits do not configure this cap.
The file is gzip-compressed on disk; this is a cumulative logical byte limit,
not retained memory or disk size.

Before writing the first excess row, `add()` raises
`RUNTIME_METRICS_BYTE_LIMIT`. The callback/resource guard records the error and
stops the collector; close preserves a readable prefix and sets
`capture_complete=false`. The simulation owner observes collector exit, stops
the active client and marks missing metrics; the case audit refuses incomplete
capture. Later joint/feedback records are permanently absent. There is no
rotation, resume or transition to the next-box resource-stop path for this cap.

The largest G7 capture was seed0: **209,247,781 bytes uncompressed**, **29,885,586
bytes gzip**, driver **3,065.135506 s**, whole run **3,142.092326 s**. The longest
whole run was seed2, **3,147.523107 s**, with 203,537,087 uncompressed bytes. All
five metrics summaries report complete. The small summaries do not record the
collector's independent start/end, so whole-run or driver time must not be
presented as its exact duration. The raw trace was intentionally not reread.

Those samples establish approximately 52-minute runs only. Linear extrapolation
cannot bound a faster simulation's wall-time sample traffic. The 128 GiB case /
384 GiB campaign disk policy does not raise the 4 GiB raw cap; the observed
largest gzip is far below those disk allowances, but available space for a full
64-box workload was not established. Full-duration coverage remains unresolved
before a claim that 64 boxes / 12 hours is supported by this collector.

Owner disposition: retain the existing threshold; no actual overrun was
observed. Before each mixed case, use completed cases from this generation for
a bytes/time projection, explicitly an estimate. Insufficient resource allowance
must stop the campaign as a resource limit, not establish container capacity.

## Compatible boundaries

- O2: the recorder prefixes records with `local_`. Rejections produce
  `local_prefilter_request` and `local_candidate_prefilter`/`local_prefilter`,
  with `native_submitted=false`. `timing_report.py:176` separates the final
  direction and accepts only its explicit service-type whitelist;
  `local_prefilter` is excluded. Only `local_request` is a local native call.
  Preparation records the rejected branch before native/position charging;
  cancellation and slice expiry are checked before charging or Atlas work.
- O3: extra score/selection records do not change the positional layouts of
  `timing_interval`, `incumbent` or `search_finished`. The original timing
  parser still reads these exact tags; incumbent updates remain selection
  events, not counts of every retained certificate. Nested preparation scopes
  use interval union and expose overlap separately.
- O4: native responses preserve `elapsed_s` and add `scene_cache` /
  `timings_s` inside valid diagnostic JSON. `NativeTimingLedger` retains the
  diagnostics as data; neither it nor the campaign report adds scene lookup,
  decode/build or seed timing to parent host elapsed. Native report totals use
  real request/response intervals, unioned within one clock domain. Cache
  retention is one exact-byte scene with at most 64 MiB wire payload; this is
  not a total native allocator/RSS guarantee.

## Other collector limits and scope

Freeze preserves the existing seed contract: 64 boxes, 42,000-second driver,
43,200-second case owner, 128 GiB per case and 384 GiB campaign. Reference capture
receives driver allowance plus 60 seconds, rather than its short-run default;
its existing caps remain 1 GiB compressed and 256 MiB metadata. No duration cap
shorter than the configured driver was introduced.

Raw sensor capture remains a bounded 2 GiB circular buffer per native buffer,
with two native buffers; the four-view survey plus return allows five initial
snapshots, and the recorded upper allowance is eight snapshots / 16 GiB payload
excluding storage overhead. It is selected-boundary capture, not a continuous
12-hour sensor archive. Preparation's compressed CDR allowance is reset for
each admitted request: 1 GiB at a 1,200-second watchdog plus 16 MiB reserved for
terminal evidence. The new rejection records consume that same allowance and
cannot silently overrun it.

No new trace-schema or time-double-counting defect was found in these reviewed
paths. Actual new live record parsing, 64-box traffic, 12-hour memory/disk
behavior, sensor-window coverage and collector-limit behavior were not executed
in this review. This is interface evidence, not a live release or capacity pass.
