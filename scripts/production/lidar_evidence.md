# Retained LiDAR evidence

Run in the installed production environment after the recorder has closed:

```bash
scripts/production/run.sh python3 scripts/production/lidar_evidence.py \
  --run RUN_DIRECTORY --output NEW_REPORT.json
```

The report is a read-only capture gate. `PASS` and `complete=true` mean at least
one retained acquisition joins raw `/livox/lidar`, stationary
`lidar_points_unmasked`, self-masked `lidar_points`, and the observer's actual
`INTEGRATED` `livox` receipt. The exact acquisition stamp and `livox_frame` must
match; the subscription observation ID is the decimal stamp. `raw_points` must
match the masked cloud count, `accepted_points` must be positive, and at least
one in-domain free/hit key must exist. No additional motion or admission change
is authorized by this audit.

An immutable full-domain `ReadCells` chain must match its `GetSnapshot` lease,
VALID generation, geometry/configuration, epoch and observed-only provenance.
The receipt must precede or equal that map's revisions/acquisition frontier.
This establishes inclusion in the same monotonic observer epoch, not voxel by
voxel LiDAR attribution. Geometry/configuration come from the archived
`runtime/launch.json` map-owner paths. Native page evidence sources must mark
known cells as sensor-derived; initial declarations are rejected. Descriptor floor/ceiling coordinates are container ABSOLUTE;
cell dimensions use the ceiling-minus-floor height. No ground truth, ideal ray
mask or default geometry is read.

If a cell page returns `INVALID_OR_EXPIRED_HANDLE`, the auditor discards the
entire prefix. It accepts one immediate restart after an acknowledged release
of that handle. The new lease must answer the same latest-revision request,
retain the owner and validity generation, and supply every page from cursor
zero. The report records both handles and the discarded page count under
`recovered_read`. A later survey stage or failure diagnostic cannot repair
an interrupted chain. An unrecovered expiry fails the audit.

Maps report actual active/free/unknown/occupied/inactive cells, columns with
any free cell, columns whose **every active cell** is free, and consecutive
vertical blocked runs (`active && state != free`). Inactive cells neither
block nor establish a free column. Native `CheckGraspLocalPaths` request/response
pairs report actual scene object counts, request budget, caller monotonic
interval, server elapsed time and available IK/collision counters. Absent
native requests are `native_metrics_status=not_evaluated`. A request with no
response requires an identity/hash-bound `local_terminal` with an ordered caller
interval and an explicit deadline/cancellation/transport outcome; otherwise
capture is incomplete. Caller-only records retain null server elapsed/completion
and empty counters. `native_call_counts` separates caller records, server
responses and caller-only outcomes; server metrics are `partial` for a mixed set,
`not_evaluated` when no server response exists. A complete evidence chain does
not make an abandoned call successful. Old missing terminals are never inferred.
Counter omissions are explicit per sample and do not
become performance claims. Server elapsed time does not identify its absolute
start or split queue, construction and search costs.

`not_evaluated`, `complete=false` and exit 1 preserve missing minimum samples.
`FAIL` and exit 1 identify malformed, contradictory or mismatched evidence.
Neither outcome supplies synthetic missing production facts. This is not an
accuracy, route-feasibility, speed or population reliability gate; it has no
98% or performance threshold. The parent's product outcome remains independent. The mutable parent manifest
is not consumed or hashed, avoiding a circular hash when the parent adds this
report to its final manifest.

All closed `sensor_window/**/*.db3` snapshots are streamed one CDR at a time.
Repeated topic/CDR hashes are counted once across snapshots; contradictory
clouds at an acquisition identity fail. Default scope is the union of retained
acquisitions, not the bag-wide duration or claimed full run. Optional
`--start-stamp-ns` and `--end-stamp-ns` restrict cloud and receipt acquisitions;
map pages remain the actual retained consumers. The report includes per-topic
bag/acquisition brackets and dedup counts. Nonempty WAL files are refused.
Each consumed original input is SHA-256 hashed before and after analysis.

For an entry-only survey, explicitly select `--consumer entry-survey`. The
auditor reads the driver's hash-bound native GetSnapshot and ReadCells CDR
records from `driver/manifest.json`, applies the same complete-map and LiDAR
acquisition joins, and reports native planning metrics as `not_evaluated`.
It never constructs a map from a coverage summary. The default `prepare`
consumer continues to require the existing preparation boundary journal.
The survey consumer admits structural occupied cells only with the archived
configuration's structural-model identity, and verified-free cells only with
the native snapshot's authority digest. Source counts report these separately
from sensor cells; neither prior claims LiDAR acquisition gain. Preparation
retains its sensor-only default; `--allow-priors` explicitly enables the same
bound-prior validation. Legacy declared-free cells remain refused in both modes.

Resource limits are explicit in the report: 64 bags, 8 GiB per file, 26 GiB
total inputs, 64 MiB per CDR/decompressed boundary, 250,000 bag rows, 20,000
boundary rows, 64 complete maps and 2,000 native pairs. Only 64 joined witness
examples are printed; the sample count includes every qualified acquisition.
Limits refuse oversized evidence and never truncate it into a pass. Output
files cannot overwrite prior reports.

Synthetic native CDR/sqlite controls exercise this same CLI, including missing
stages, wrong stamp/frame/observation/map identity, in-domain evidence absence,
invalid validity/provenance, incomplete pages, byte hashes, native identity,
any-height versus all-active-column clearance, unknown fragmentation, snapshot
deduplication and acquisition scope. They do not certify a live sensor:

```bash
scripts/production/run.sh env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest \
  scripts/production/test_lidar_evidence.py -q
scripts/production/run.sh python3 scripts/production/test_lidar_evidence.py \
  --write-controls NEW_FIXTURE_DIRECTORY
scripts/production/run.sh python3 scripts/validation/gate_controls.py \
  --config NEW_FIXTURE_DIRECTORY/controls.json --output NEW_RESULT_DIRECTORY
```

`--input invocation.json` is the same official CLI with a JSON invocation
containing `run`, and optionally `start_stamp_ns` / `end_stamp_ns`; it supports
the shared gate-control runner without a wrapper around private helpers.

The total-input allowance covers up to eight2GiB snapshot payloads (16GiB)
and8GiB for SQLite overhead plus native/map evidence. It is independent from
RAM and the case disk budget; any actual bound exhaustion still refuses.
