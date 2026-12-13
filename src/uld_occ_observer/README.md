# Independent ULD occupancy observer

This package owns the O OctoMap observation backend used by the selected
complete-operation map reader. It integrates measured observations and serves
immutable snapshots with bounded leases. It does not choose placements, infer
box instances, attach payloads or authorize robot execution. Map evidence and
snapshot leases are not execution permission. Acceptance remains separate from
implementation and is bound to each run's source/configuration receipt.

## Ownership and data flow

`OpticalDepthPreprocessor` filters read-only optical XYZ in meters using inclusive
`depth_z_min_m` / `depth_z_max_m`. `UldFrameAdapter` applies the acquisition-stamp
rigid transform once to surviving endpoints and the true camera origin.
`UldDomain` restricts evidence to the authoritative container geometry.
`ObservationStore` publishes blocks and identity. `OccupancyGrid` is the only
probability writer. Rays use real endpoints; there is no Euclidean maxrange
truncation. Frame hit/free sets are deduplicated, with hit winning. Rejected
points generate neither hit nor free evidence.

`discretize_endpoints` defaults to false: every accepted endpoint casts a free
ray. Setting it true keeps the first original endpoint in each OcTree cell for
the free ray, so that evidence can change with input order. Occupied cells are
still collected from every original endpoint. The default
`config/observer.yaml` bytes stay unchanged. Writing the field into a loaded
file changes the configuration digest.

Normal updates retain one OcTree. The probability profile is hit=.7, miss=.4,
threshold=.5, clamps=.1192/.971. Unknown is distinct from free. No timed decay or
unseen-interior fill occurs. Only actual accepted free rays lower occupancy.
`observed_revision` advances on accepted nonduplicate observations;
`map_revision` advances only on probability/known-state changes. All-filtered
frames return NO_VALID_POINTS without advancing either revision or freshness.

Grid resolution defaults to 0.01 m. The origin is (-length/2,-width/2,floor_z).
Cells use the legacy nominal-center active rule, including chamfer boundaries.
`configuration.cpp` reads the Python authority's exported descriptor and checks
its artifact digest; it does not invent another geometry hash. Export is offline;
the running node has no external cargo mapper, planner or Python geometry
dependency. Its own `SnapshotRepository` manages snapshot leases; no planning
or motion authority is delegated to those handles.

Snapshots share immutable 8x8x8 blocks. An acquisition copies the block registry,
not the tree. Repeated acquisitions reuse the current snapshot. Surface is lazy
and cached: highest occupied top plus known/active counts; it is not a support
certificate. `SnapshotRepository` owns at most 8 handles across 2 pinned map
revisions. TTL=5 steady-clock seconds, idempotent release, explicit pressure
failure, and ongoing reads retain ownership. TTL and max_age never delete cells.

Checkpoint/restore is explicit, full-probability OcTree serialization plus a
checksummed metadata bundle. Restore validates before replacing state, creates a
new epoch and invalidates old handles. Restored timestamps reject old frames;
old-epoch duplicate tokens are not revived. No .bt maximum-likelihood export is
used. No ordinary observation invokes full-tree serialization or reconstruction.

## Build

Use a dedicated build/install and source only the ROS underlay:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select uld_occ_observer --build-base build_observer --install-base install_observer --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
```

The CMake contract pins `/opt/ros/humble/share/octomap`, exactly 1.9.8; verify
`ldd install_observer/uld_occ_observer/lib/uld_occ_observer/observer_node` as well.
ROS-free build: `cmake -S src/uld_occ_observer -B /tmp/observer-core -DOBSERVER_WITH_ROS=OFF`
then `cmake --build /tmp/observer-core -j2`.

Export the geometry with the same workspace authority and active scene used by
the planning consumers. From the workspace root, the default deployment is:

```bash
PYTHONPATH=src/luggage_description python3 src/uld_occ_observer/scripts/export_geometry.py --scene-config src/luggage_description/config/scene_tf_deploy_update.yaml --out /tmp/observer-geometry.yaml
```

For a non-default scene, pass its actual configured path instead. Reusing an
export from another scene/revision does not establish matching geometry.

`config/observer.yaml` is the single configuration input for resolution, optical
Z limits, clock domain, and `cargo_support_z_max_m`. That value is container-frame
absolute Z: a lidar endpoint at or above it is a ceiling return and does not
become occupied cargo. It is frozen on startup; changing it starts a new
owner. ROS launch parameters configure transport only. No live parameter callback
mutates dimensions or filter bounds in another layer.

## Standalone ROS

```bash
source install_observer/setup.bash
ROS_DOMAIN_ID=77 ros2 launch uld_occ_observer standalone.launch.py geometry_file:=/tmp/observer-geometry.yaml input_mode:=service
```

The launch starts only the observer. Camera subscription requires
`input_mode:=subscription optical_frame:=<actual-optical-frame> cloud_topic:=<raw-optical-pointcloud>`.
LiDAR-only subscription needs no optical frame: set `input_mode:=subscription
lidar_cloud_topic:=<stationary-XYZ-topic> lidar_frame:=<physical-laser-frame>`.
For Gazebo use `use_sim_time:=true`; do not use a wall-time stamp for a simulation
frame. TF lookup uses the acquisition timestamp, with a 100ms bound and no latest
fallback. Raw depth image deprojection belongs upstream. The cloud adapter handles
organized row padding and FLOAT32/FLOAT64 XYZ; unsupported endianness/layout is
explicitly rejected. Configure the exact optical frame; relabeling a non-optical
cloud is invalid.

All endpoints are under `/uld_occ_observer`:

| Endpoint | Contract |
|---|---|
| integrate_observation | Service mode only; raw optical PointCloud2 + same-stamp T + sensor/id/epoch/geometry identity; returns receipt. Subscription and service writes are mutually exclusive. |
| get_snapshot | Acquisition time is sampled from the node ROS clock after acquiring the store writer lock, alongside snapshot selection and verified-empty expiry; caller supplies max_age_ms, allow_stale and optional exact revision/epoch. Returns pinned identity, age and stale flag. |
| read_cells | Handle, half-open integer ROI, cursor, limit (1..65536); x-fastest state/logodds page with original snapshot identity. |
| read_surface | Handle, cursor, limit (1..65536); x-fastest XY columns; has_occupied=false means top_z has no geometric meaning. |
| release_snapshot | Idempotent handle release. |
| reset_observation | expected_epoch and nonempty reset_id; resets only on matching epoch. |
| checkpoint_observation | operation checkpoint/restore, path and expected_epoch; unknown operations return UNSUPPORTED_OPERATION. Existing checkpoint files are not overwritten. |
| receipts | Each submitted observation's result and stage/queue timing. |
| health | Metadata, revisions, queue/resource counts, and capabilities. The timer period is 500 ms, so the topic is 2 Hz. Health reads the worker cache and does not take the integrate lock. |
| get_observation_status | epoch, sensor id, observation id. Returns NOT_SEEN, QUEUED, PROCESSING, COMPLETED, REJECTED, or EXPIRED. NOT_SEEN means the server has no record. |
| wait_snapshot | Deferred response. Returns a snapshot whose observed revision includes the target or a later success, or TIMEOUT, EPOCH_MISMATCH, REJECTED, or WAIT_PRESSURE. |
| get_resource_usage | Current and peak bytes for shared blocks, view directories, surface cache, in-flight responses, the entry queue, and the receipt ledger. Uncovered allocator overhead stays marked. |

The worker queue holds at most two waiting observations, one processing. Queue
pressure returns QUEUE_FULL instead of replacing frames. Transport receipt time,
TF/adaptation and DDS accounting must be measured by the acceptance harness as
well as core receipt timings. Requests serialize mutations inside the store;
queries operate on immutable snapshots after acquiring ownership.

## Offline replay

`observer_cli --help` describes the executable. It takes `--geometry`, `--config`,
`--commands` and `--out`. Commands are a YAML sequence. Integration fields are
sensor_id, observation_id, optical_frame, clock_domain, geometry_hash, epoch,
stamp_ns, points_m (XYZ rows), and transform (stamp_ns, row-major rotation[9],
translation[3]). The runtime never fills missing identity/TF from guessed values.
`lidar_xyz: true` selects finite sensor-frame XYZ instead of optical positive-Z
depth filtering; omission retains optical semantics. Optional `structure_terminal`
contains one binary label per input point and is valid only for LiDAR. A terminal
label suppresses the cargo hit and leaves the endpoint voxel unobserved; it never
declares that voxel free. These fields match the ROS observation ingress.

Surface `top_z` is the upper face of the highest occupied voxel, not the measured
endpoint height. At 0.02 m resolution, any occupied `iz=0` cell has a surface top
0.02 m above the configured floor, including a hit exactly on that floor. The
CLI does not classify floor returns or exempt low occupied cells from collision.

Other operations: diagnostics; acquire(now_ns,max_age_ns,allow_stale,
expected_epoch,expected_revision); cells(begin,end,cursor,limit,handle);
surface(handle); release(handle); reset(expected_epoch);
checkpoint(path); restore(path,expected_epoch). Omitted query handle uses the
last acquired handle. Responses retain stage counts/timings and status. Optional
expect_status declares an expected negative case. Exit 0 means all command statuses
matched; exit 3 means mismatch/invalid input. It is a replay primitive, not the
O0--O9 acceptance runner. Cursor supplies independent oracles and the test driver.

## Verification boundary

A build and a minimal command replay demonstrate wiring only. Formal probability,
ray/grid boundary, snapshot concurrency, long-running resources, performance,
failure capture and sensor simulation are delegated for independent validation.
Neither the source code nor a successful replay establishes D555 accuracy,
production packing success or a performance advantage over the existing grid.

## 2 cm repair acceptance tools

`test/benchmark/repair_s0.py` freezes the 2 cm / 5 cm case manifest and the
offline judges for O5 through O9. It does not change observation, snapshot, or
ROS behavior. P95 is the ceil(0.95 n)th ascending sample. O6 is the 96-group
2 cm and 5 cm matrix, matched by group id and load parameters; repeating one
group does not cover the matrix. A missing read-view or cache attribution
cannot pass the resource gate. Schema `occ_octomap_repair_s0_v2` adds snapshot
epoch, revision, and content hash. A v1 ledger is judged without filling those
fields, so a missing identity is not_evaluated rather than rewritten into a pass.
Timing, age, health, and resource samples must be finite and nonnegative.
A missing sample is not_evaluated. NaN, infinity, a boolean, or a negative
value fails by name. The judge does not fill those samples during replay.
A synthetic fault that the judge names is not a live capture
certificate, and it is not a product score.

## Opt-in update profiling (performance diagnosis)

`ObservationStore::integrate(frame, ProfileMode::Stages)` records disjoint lock,
validation, fingerprint, dedup, Z filter, transform, ray preparation, fusion and
publication spans. `Detailed` additionally times per-ray generation/filtering and
per-cell tree/block work. Default `Off` has no diagnostic clock calls/counters;
legacy receipt timing fields remain. Per-key domain, hash-insert, hit-erase, and
release clocks are not provided: `split_key_timers` is `not_provided` and those
fields are omitted, not written as zero. Set release still happens before the
receipt total is closed. These modes are per-call measurement inputs, not mutable
map settings. No new sensor filtering, ray sampling or clipping is introduced.
ROS messages and production node retain default-off behavior; this first
profiling interface is native/offline, not a claim to measure ROS TF lookup or
middleware costs.

Receipts expose `profile` via `receipt_to_yaml`. `stage_visited` means a span was
entered, not that an exceptional path completed. Nested spans must not be added
to their parents. `profile.fusion_breakdown` is an additive field. Older readers
ignore it. It does not change ROS messages, the configuration digest, default
YAML, or business DTO meaning. `receipt.fusion_ms` still ends after finalization;
`stage_ms.fusion` does not. Do not subtract those two clocks and call the
difference allocation or tree update.

`fusion_breakdown.collected` is true for Stages and Detailed. Off serializes
`collected: false` and null phase times, visited flags, and mutation sizes, so
an uncollected zero is not a measurement. ApplyBatch starts before `grid.apply`
and ends when that vector returns: previous-node search, the OctoMap update,
and mutation creation. BlockBatch builds one frame's block directory, copies or
creates each touched block once, writes cells through that directory, and
commits those blocks into the persistent registry. Directory initialization,
the first copy, the cell writes, and commit are inside BlockBatch. The directory
and temporary block objects are destroyed inside `stage_ms.fusion` and outside
both phases. The directory is not reused on the next frame, and a block already
published to a snapshot is copied rather than updated in place. Each block stores
512 fixed slots, a known-bit bitmap, and a known count. Unknown is the clear
bit, so a zero log-odds value remains a known free cell. `copied_cells` and
`scanned_cells` count known slots, not the fixed capacity. `cell_block_bytes`
is `sizeof(CellBlock)`, including any padding.

`fusion_remainder_ms` is Fusion minus those two phases, computed by
the benchmark from one frame; it is unclassified work plus boundary overhead,
not a memory-allocation measurement. `mutation_size * mutation_element_bytes`
is a vector-footprint product, not RSS and not bytes allocated over the frame.
Off does not read these clocks or write these counts. The existing Detailed
per-cell tree and block timers are not the attribution for this breakdown. `rays_with_active_keys` is based on visited grid cells, not an
analytic segment/hull test. `copied_cells` counts entries actually copied from
old immutable blocks. Array/map object overhead is not a byte-memory measurement.

`Snapshot::surface(&profile)` reports actual cache-hit state, block-entry scan
count, lock/build/total time. `scanned_cells` counts stored block entries visited
by that rebuild. `domain_init_*` records whether this call executed the one-time
column active-count walk, how many geometry cells that walk visited, and its
time. A null profile is Off: domain init is not collected, and serialization
says `not_collected` instead of emitting zeros. The first surface total includes
domain initialization when that call performs it. A cache hit reports both scans
as zero. Statistics belong to that query and do not change the snapshot or any
older snapshot. A surface query after a changed map revision may rebuild; the
second call on the same snapshot must hit the cache. Column active counts are
immutable after publication and are computed once per domain.

Build `observer_profile_cli` with the normal package or the ROS-free CMake build.
It reads one lossless frame file at a time. Manifest paths are relative to the
manifest file; frame schema is the same as observer_cli integration input:

```yaml
case_id: unique-case-window-id
mode: detailed  # off / stages / detailed; frozen for this process
surface: true
state_digest: false  # tree hash; also hashes the ROI and surfaces already queried
frames:
  - path: frame_000.yaml
    sha256: actual-sha256-of-exact-frame-file-bytes
    warmup: true
    expect_status: INTEGRATED
```

```bash
observer_profile_cli --geometry geometry.yaml --config observer.yaml --manifest window.yaml --out window_samples.yaml
python3 scripts/g3/occ_observer_profile_report.py --samples window_samples.yaml --out fresh_report_directory
```

The runner appends/flushed YAML documents and refuses to overwrite existing
output. Rows contain numeric timings/counts, original input SHA, output identity,
mode, status, process CPU and peak RSS (not current RSS). Load/parse, checkpoint
hash, ROI/surface content hash, and external query timings are separate;
JSON/YAML serialization and file IO are outside the integrate stopwatch.
The content hash is SHA-256 of the ROI page and surface columns already
returned. It does not query the map again.

`test/benchmark/fusion_benchmark.py` is the reusable fusion attribution runner.
It calls this CLI. `rehearsal` is a small functional pass and is not a
performance sample. `baseline` and `stages` keep every warmup and scored frame.
A window with fewer than 30 scored frames is incomplete. P95 is the 29th of 30
sorted samples, and the median is the mean of the 15th and 16th. One failed
window stays failed; windows are not averaged into a pass. Reference latency
gates are reported and are not a new product gate. Invalid inputs are preserved as named
failure rows and exit3. Exit0 means collection completed, not product acceptance.
The report writes raw_samples.jsonl, WORKLOAD_COUNTS.csv, STAGE_TIMINGS.csv and
summary.json; it returns4 for <30 scored rows per window and3 for invalid records.
It does not pool independent windows. Cache-hit and build samples are classified
by actual cache_hit, not by request position. Unprofiled queries have unknown cache
classification. Detailed timings are perturbed diagnostics until overhead is
measured; use matched off-mode runs for latency decisions.

Frame-local bitmap deduplication:

`OccupancyGrid` owns two-bit classification scratch (unseen/inactive/active).
Each `collect` clears it, including after a failed frame or domain change. Keys
outside the integer grid bounds are rejected before indexing; inactive chamfer
cells inside those bounds are remembered. All original DDA rays and endpoint
admission rules remain unchanged. First active visits append to a unique free
vector; every admitted endpoint still enters the occupied KeySet. Global hit
precedence filters that vector before each key receives one probability update.
Diagnostic active/inactive/duplicate counts retain their old meanings.

Scratch defaults to a 64 MiB limit, configurable through the `OccupancyGrid`
constructor's `bitmap_limit_bytes` argument (not a new ROS/YAML setting).
Checked dimension multiplication and allocation report
`FRAME_BITMAP_SIZE_OVERFLOW`, `FRAME_BITMAP_LIMIT_EXCEEDED` or
`FRAME_BITMAP_ALLOCATION_FAILED`; there is no automatic resolution reduction.
At 149x197x148 the two-bit scratch is about 1.09 MB. The unique free vector,
occupied set and tree are additional memory, not covered by this scratch cap.
The vector stores OcTreeKey values, not uint32 linear IDs.

The caller owns `OccupancyScan`. Failure may leave a partial prefix, but
`apply` rejects it with `INCOMPLETE_OCCUPANCY_SCAN`; the next `collect` overwrites
both output and scratch. Store applies only after collect succeeds, under its
existing single writer lock. This change adds no threads, endpoint merging or
custom DDA and makes no performance-gate claim.

Profiling implementation checks:

```bash
ctest --test-dir /tmp/elfin-observer-perf-build --output-on-failure
OBSERVER_PROFILE_CLI=/tmp/elfin-observer-perf-build/observer_profile_cli python3 -m pytest -q src/uld_occ_observer/test/test_profile_cli.py src/uld_occ_observer/test/test_profile_report.py src/uld_occ_observer/test/test_fusion_benchmark.py
```

Formal workload matrices, overhead qualification and evidence obligations are in
`docs/archive/plans/occ/OCC_OCTOMAP_PERF_DIAG_G1_20261026.md`; Cursor Grok executes them after
receiving the exact implementation revision. No clipping optimization is included.

### ApplyBatch ownership and diagnostics

`OccupancyGrid::apply` alone owns probability writes. It reads each unique key's
old state once, uses OctoMap's sensor-model operation on a stack node, and writes
the resulting log-odds through `setNodeValue`. Existing unchanged probabilities
produce no mutation; an unknown cell is not a known zero-log-odds cell.
Borrowed tree nodes are never modified or retained across updates (a search can
return a coarse, pruned leaf). `apply` is not a transactional rollback interface.

`apply_breakdown` adds frame-level write-loop, inner-update and prune durations,
and considered/unchanged/written counts. Off emits null values; counters are
derived once from the unique scan and mutations. ApplyBatch still includes all
work required before BlockBatch can publish the updated snapshot. No per-key
clock is added. The benchmark CLI separately validates parent probabilities and
hashes a losslessly pruned copy outside integration/query timing; the raw tree
SHA remains available, and canonical checks do not repair inconsistent parents.

Leaf writes use lazy evaluation. A changed batch calls `updateInnerOccupancy()`
and `prune()` once before returning; an unchanged batch skips both. These full
tree traversals are timed inside ApplyBatch, not moved to a query or later frame.

If probability writing or mutation allocation throws, the batch has no rollback:
tree, blocks and identity may disagree and lazy parents may be unfinished. The
owning store must be discarded/reset or restored from a consistent checkpoint
before reuse. Allocation-failure recovery is not claimed by this optimization.
Incomplete scans and invalid endpoints are separately rejected before apply.
The former per-key Detailed `tree_update` span is no longer collected; use the
frame-level `apply_breakdown`, whose write loop includes queries and mutations.

## Declared initial empty ULD and separate LiDAR input

Call `/uld_occ_observer/initialize_empty` (`InitializeEmpty`) explicitly with the
current epoch, exact geometry/config digests, a declaration ID and declaring
authority. It atomically creates a new epoch and known-free active hull blocks,
without fabricating a sensor frame: observed_revision and acquisition time remain
zero. Same declaration replay is idempotent. A second initialization in the same
owner lifetime, including after reset, refuses. Ordinary startup/reset remains
unknown. Checkpoints preserve declaration provenance and sensor overrides.

SnapshotIdentity carries initialization_id/declared_by/initialization_stamp_ns;
ReadCells.evidence_sources is0 unknown/inactive,1 sensor,2 initially declared free.
Declared free log_odds=0 is a placeholder, not an inferred sensor probability.
Declaration-only leases use initial-condition validity; their age is still
reported, never refreshed. Once observations integrate, normal sensor-age
admission applies. Static ULD/pedestal collision geometry remains mandatory in
the complete-operation planner. Planned places never refresh this declaration.

Subscription mode also accepts `lidar_cloud_topic:=<stationary-XYZ-topic>` and
`lidar_frame:=<physical-frame>` with separate sensor ID `livox`. Both streams use
the exact same store, ray fusion, snapshots and resolution. XYZ laser returns
bypass optical-Z filtering and use stamped physical-origin TF to container_link.
The installed observer_lidar_node.py admits `/livox/lidar` stationary scans and
forwards unchanged fields/header to `/luggage/observation/lidar_points`. The
operation launch wires both streams; operation_lidar_topic/operation_lidar_frame
are configurable. PointCloud2 XYZ32/XYZ64 are supported. Driver-specific custom
messages require upstream conversion. Moving-scan deskew and new self-point
segmentation are not supplied by this adapter.

The joint_operation diagnostic client still requires --start. Its default
initial condition is the user's declared empty ULD; it no longer requests
portal_observe_sim unless explicitly supplied through diagnostic view arguments.

Snapshot reads sample the local clock while holding the store lock, then release
that lock before taking the lease-directory lock. Clock callbacks must be local,
nonblocking and must not call the store. GetSnapshot and WaitSnapshot share this
boundary; fixed-time offline callers retain exact supplied-time semantics.
Evidence genuinely ahead of that clock remains INVALID_QUERY_TIME (including
allow_stale); the server logs query/evidence times and selected map identity.

For a bounded engineering provenance run only, `ELFIN_OBSERVER_FLOOR_EVIDENCE`
may name a new directory under that run's evidence root. The integration worker
then records receipt identities and accepted source endpoints landing in the
bottom active voxel layer, after committing the actual update and outside map
locks. Records preserve subvoxel coordinates, original point indices, source
fingerprint, applied transform and structure-terminal labels. They cannot prove
the physical reflector or reconstruct every log-odds update. No consumer reads
this file. The 512 MiB byte cap reports incompleteness; normal teardown writes
`summary.yaml`. An absent summary is incomplete evidence. Unset means no hook,
files or endpoint pass. Diagnostic IO contributes to worker/caller latency;
these runs are not clean performance samples. This does not authorize clearing
occupied cells or changing floor/support geometry.

Queue admission uses startup-only `ingress_queue_capacity` and
`worker_queue_capacity` parameters (default 2, valid range 1..64). Full queues
refuse new work with `QUEUE_FULL`; they never evict admitted observations.

## LiDAR grazing anti-clearing margin

A shallow beam can cross several surface voxels just before its hit.
The optional `lidar_free_ray_pullback_m` key shortens the free portion
of a LiDAR ray while preserving the hit. It grants no support or free
space. The largest of the global, LiDAR file and LiDAR ROS margins applies
to LiDAR. Depth uses only the global `free_ray_pullback_m`.
An omitted key and the default ROS parameter both contribute zero.
The file bytes bind the map identity. Any positive ROS override also
contributes to the policy digest, even when the file margin is larger.
Use the file key for reproducible profile, CLI and Newton replays.

A removed obstacle can clear when subsequent rays extend sufficiently
far beyond it. A nearby background may leave too little clear-ray length.
The synthetic `observer_static_top_hold_checks` cover terminal bands,
through-rays, static retention, unknown cells, corridor clearing and depth.
Keep the option off by default pending historical corridor and removal
verification. See `docs/status/OCC_HYSTERESIS_OFFLINE_EVAL_20261211.md`.

## Optional occupancy hysteresis

`occupancy_free_threshold` is a probability, default `0.5`, equal to
`occupancy_threshold` (disabled). Omitting it also follows the occupied
threshold. Disabled updates, plain OcTree checkpoint bytes and configuration
identity remain compatible with the previous model. To preserve the historical
byte-based config digest, an explicit disabled scalar must occupy its own YAML
line; only that line is removed from identity input. Enabled thresholds remain
in the digest. The ROS override is `lidar_occupancy_free_threshold`; without an
override, a disabled file policy follows the effective occupied threshold.

When enabled, UNKNOWN/FREE becomes OCCUPIED at or above the occupied threshold.
An occupied cell remains occupied through the band, becoming FREE at or below
the lower threshold. The lower threshold must be finite, at least
`clamping_min`, and no greater than `occupancy_threshold`; unreachable thresholds
are rejected so saturated cells can still clear under repeated misses.

OcTree stores probabilities only. `OccupancyGrid` retains the occupied finest
keys within the band; this state supplies both old/new mutation classifications.
Store applies those mutations to its immutable Blocks. Consumers must use the
Block's `occupied` bit, never reclassify its log odds. Enabled checkpoints wrap
the full-probability OcTree bytes with the version, thresholds and sorted band
keys. Restore validates the policy and band keys, then rebuilds Blocks through
`OccupancyGrid::occupied`. Plain old checkpoints are accepted only with the
disabled policy; restoring them under enabled hysteresis is refused because the
missing state is ambiguous. Configuration identity also prevents policy rebinding.

The default remains disabled pending the complete offline adoption gate. See
`docs/status/OCC_HYSTERESIS_OFFLINE_EVAL_20261211.md` for fixed-input frame replay,
real-bag metrics, clearing checks and the explicit adoption decision. No online
fresh-snapshot certification is replaced by this classifier.

### Local LiDAR surface evidence

The optional file key `lidar_local_surface` defaults to false. In a LiDAR-only
observer simulation set `runtime.operation_lidar_local_surface: true` to include
it in the frozen map configuration. A previously occupied voxel gets one eighth
of the usual miss log odds if four or more distinct same-scan hits within two
cells on its Z layer span both sides of both axes. Without those hits normal
clearing resumes immediately. This never adds a hit or qualifies support.
The factor is experimental. It delays clearing around a persistent small hole.

### Enable BoundedSurface in a standalone observer

Copy `config/observer.yaml` to a separate file and add the following key.

```yaml
lidar_ray_policy: bounded_surface
```

Use measured LiDAR endpoints. Leave `discretize_endpoints` and
`lidar_local_surface` false. Supply a LiDAR topic and leave `optical_frame`
empty. Service input and mixed depth subscriptions fail at startup.

```sh
ros2 launch uld_occ_observer standalone.launch.py \
  geometry_file:=/absolute/path/geometry.yaml config_file:=/absolute/path/bounded.yaml \
  input_mode:=subscription lidar_cloud_topic:=/luggage/observation/lidar_points \
  lidar_frame:=livox_frame
```

The health topic reports `lidar_ray_policy` and `config_digest`. The policy
line contributes to the configuration bytes hashed for receipts and snapshots.
Omitting the key keeps the original Recorded behavior and digest. Explicit
`recorded` adds file bytes and therefore changes the digest. Reset clears
evidence and keeps the policy. Restart to change it.

Read-only snapshot leases remain available. Checkpoint and restore return
`RAY_POLICY_CHECKPOINT_UNSUPPORTED` because checkpoints omit measured heights.
For native CLI replay set `lidar_xyz: true` on every observation.
The joint-operation Python snapshot reader rejects the new key. Keep it
out of shared production profiles.

### LiDAR miss ablations

Use a fresh OccupancyGrid for each RayPolicy. Set the last member of
OccupancyScanOptions when replaying measured LiDAR endpoints in container_link.
The default Recorded policy keeps the existing configuration and checkpoint
contract. None of the following experiments use its four-sided stencil or
one-eighth factor. Only BoundedSurface has the standalone opt-in above.

| RayPolicy | Negative evidence |
|---|---|
| Surface | Compare the ray exit and endpoint to the last measured horizontal height in an occupied voxel. |
| Repeat | Count a signature once until the signature changes or the voxel gets a hit. |
| SurfaceRepeat | Classify first, then suppress matching negative signatures. |
| ConfirmedSurface | Use Surface only after occupancy has reached the existing upper clamp and two orthogonal, adjacent cells corroborate the measured height. |
| BoundedSurface | Suppress only grazing misses on a confirmed surface. Give a contested clear ray half weight and all other misses full weight. |

The height is the highest measured hit in the most recent hit frame. The model
assumes a horizontal local plane. Preserve the most conclusive ray per voxel
per scan, preferring penetration over ambiguity over grazing. Hits override all
three. An exit more than 10 mm below the measured surface or a return more
than 25 mm below it gets a full miss. A cargo ray terminating within 8 mm of
the plane and 40 mm horizontally of the exit gets no miss. Other rays on the
measured voxel get one sixteenth of a miss, bounded below by the occupied log
odds threshold plus 0.15 without raising a lower value. Unknown voxels get no
inferred evidence. The signature quantizes position, azimuth and elevation,
and range to 5 mm, 0.2 degrees, and 30 mm respectively. Same-frame ties use
the lexicographically greatest signature.

BoundedSurface uses the same saturation and two-axis history test as
ConfirmedSurface for grazing. A clear ray is contested when this frame hits
both sides of both horizontal axes, within two cells on the same layer,
and the four nearest measured heights span at most 8 mm. Each contested
scan still reduces log odds. With the default model one isolated hit survives
four half misses and clears on the fifth. This is a synthetic regression
condition. It makes no timing guarantee for removing actual cargo. The
experimental policy has no probability floor and never deduplicates
successive penetrations. A per-frame key filter only skips absent historical
heights. Positive matches always require the original full-key check.

These experiments require original endpoints and sequential collect/apply
pairs. They refuse policy changes without reset and do not support checkpoints.
Repeat can suppress repeated genuine clearing rays indefinitely. Surface can
retain isolated clutter. Even ConfirmedSurface can delay removal near a
persistent plane. Evaluate obstruction removal and real corridor regressions
before considering online use. The focused CTest is observer_ray_evidence_checks.
