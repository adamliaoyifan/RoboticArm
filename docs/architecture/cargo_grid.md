# Cargo grid: one resolution and one map owner

## Fresh sensor-free transition evidence

An O snapshot's `last_integrated_stamp_ns` is the maximum across sensors;
another sensor may integrate an older acquisition later. It cannot establish
cell-level post-release freshness. `ObserverSnapshotPort` retains a bounded
journal of the existing reliable `/uld_occ_observer/receipts` stream. A fresh
transition proof requires every `INTEGRATED` observed revision between two
immutable complete snapshots, with each original acquisition stamp strictly
after the supplied settled stamp. Missing, conflicting, expired or malformed
receipt windows fail this additional proof without invalidating ordinary map
captures. Receipt arrival order does not replace the owner's revision order.

Both snapshots must retain the same O owner epoch/configuration, geometry,
clock, validity generation, scene, initialization and verified-empty authority,
native grid and active mask. Only a previously non-sensor-free cell becoming
sensor-free is returned. Unchanged old free, initial/verified free, structural,
occupied, unknown and inactive cells confer no new clearing evidence. G is
outside this proof because its write/geometry restoration paths differ.

This result establishes temporal provenance at the map's native granularity.
It is not a sensor accuracy bound, full-object geometry observation or authority
to remove independent attachment/static-object uncertainty allowances. Those
spatial qualifications remain explicit obligations of a geometry consumer.

## Initial declaration and native observation contract

The complete-operation G composition sets `require_initial_declaration=true`.
Before the first authorized initializer succeeds, the Store rejects observation
transactions with `WAIT_INITIAL_EMPTY_DECLARATION`, without advancing sensor
time or deduplication. The transaction lock orders initialization and observations;
no timing sleep or first-frame race controls which evidence survives. Default
standalone G remains immediate measured mode. After resetting an initialized
owner, real observations may rebuild the map; reset never redeclares it empty.
This startup policy participates in the owner's effective configuration digest.

G's `/cargo_map/initialize_empty` accepts an explicit `InitializeCargoEmpty`
declaration bound to producer, UUID epoch, effective configuration and geometry.
ID and declaring authority are mandatory; the owner records acceptance time.
One declaration per owner lifetime is allowed, before observed/committed/pending
map facts. Exact retries are read-only; conflicting requests and retries after
reset are refused. Acceptance rotates the UUID. Reset removes the declaration
without permitting a second initialization within the same owner lifetime.

Declared active native cells are FREE with source `INITIAL_EMPTY=3`; inactive
cells remain UNKNOWN. This is separate from sensor log odds and sensor history.
Measured hits/misses replace declaration at the affected cells, including when
fusion yields UNKNOWN. Geometry removal restores current measured evidence or,
if none exists, the still-current declaration. Free surface columns retain
`initial_empty` confidence while any active voxel relies on declaration; occupied
tops use their actual sensor/geometry provenance. Cell and surface query wire
code3 represents declaration. Native grid resolution and fusion are unchanged.

Frozen snapshots and OperationMapSourceV2 preserve initialization ID, authority
and original stamp, also after measured updates. Initial VALID admission uses
the usual index/projection integrity predicate without inventing a sensor stamp
or observed revision. Declaration-only readers retain the original declaration
stamp and scene time basis; elapsed sensor-age limits do not expire this initial
condition. Clock reversal and invalidated/reset identity still refuse admission.
Incoming measured frames enforce acquisition freshness. Snapshot readers use an
explicit `map_static_environment` policy: under the confirmed stationary-world
premise, known cells persist when sensors look away, retaining original stamps.
They do not expire merely because acquisition age grows. Read-token/lease TTL,
epoch, validity generation, configuration, coverage and content checks still
apply. Dynamic/default readers retain acquisition-age admission. New contents
require plan recertification; reset or a known incident invalidates affected
evidence. Persistence never invents fresh observations or free space. A source identity alone
does not assert G full-operation launch/driver qualification.

Full-depth acquisitions use `OccupancyMapStore.apply_update` with
`INTEGRATE_DEPTH_VIEW`; sensor callbacks never mutate the owned mapper directly.
The owner integrates measured native-grid rays and atomically publishes query,
snapshot, acquisition provenance and lifecycle updates. Retry identity includes
modality, original source frame and acquisition stamp, so simultaneous RGB-D and
LiDAR observations remain distinct. The adapter must supply acquisition-time TF
and admitted stationary/self-masked observations. Full rays do not inherit the
legacy semantic cargo height crop. This transaction contract alone does not
qualify a sensor adapter, empty initialization or G whole-operation execution.

G's opt-in physical ingress accepts the same stationary/self-masked optical and
LiDAR streams as O. Enabled topics require explicit source frames and range
bounds; actual topic/frame/range policy participates in effective configuration.
The adapter resolves acquisition-time TF and transforms the sensor zero to its
ray origin. RGB-D uses configured optical-Z limits; LiDAR retains finite nonzero
XYZ without inheriting those limits, matching O's input contract. Optional
calibrated LiDAR `structure_terminal` labels suppress only their own cargo hit;
their measured free prefix stops before their endpoint cell. Labels
are aligned through filtering and included in transaction identity. Invalid
layout/labels or unavailable acquisition TF cannot produce partial map writes.
Legacy semantic subscriptions and transactions remain available independently.
Mapper parameters are `physical_optical_topic` / `physical_optical_frame`,
`physical_lidar_topic` / `physical_lidar_frame`, and shared
`physical_range_min_m` / `physical_range_max_m` (RGB-D optical depth only).
Empty topics disable physical subscriptions. An enabled RGB-D source has no
implicit depth fallback; composition supplies the actual observation bounds.

Ordinary physical endpoints inside an active native cell contribute hits even
near a usable-volume face. Such a face is map authority, not proof of a wall
return. Native DDA clips measured rays to grid authority, excludes each ray's
own endpoint cell, and does not infer free space from zero-length corner touches.
All ordinary hits are retained; bounded free-ray sampling rotates across actual
intersecting rays. Hit evidence wins over free evidence within an acquisition.
The old conservative `admit_depth_ray` / `integrate_depth_view` helpers retain
their explicit terminal-band semantics for legacy callers; the physical Store
transaction uses `integrate_physical_rays`. No declared-empty layer may silently
replace missing or suppressed ordinary measured-hit evidence.

G depth transactions expose a bounded `details.depth_observation` summary after
the ray kernel runs, including on `VIEW_EMPTY` refusal. It contains finite-point
and sampled-ray counts, native hit/free-cell counts, mapper revisions before and
after integration, acquisition modality/frame and processing time. It contains
no point arrays. Input validation failures before the kernel have no fabricated
summary. These diagnostics do not advance observation time or change map/source
admission; rejected empty coverage retains the existing snapshot and lifecycle.
The existing physical-input status topic transports this same summary.

`luggage_description/config/cargo_grid.yaml:resolution_m` is the sole deployment
default (0.01 m). Shared configuration belongs to description because mapper,
packing and planning all depend on it; putting the shared bound in perception
would reverse the planning dependency. `cargo_grid_parameters` is the node/launch
adapter; `cargo_grid_contract` is pure geometry/validation.

OCC uses this resolution on XYZ; `surface_map_2d` projects those exact cells onto
XY. Its occupied height is the upper face of the highest active occupied voxel,
clamped to the ceiling, so quantization may overestimate the top by one cell.
A smaller grid is not improved sensor accuracy. No interpolation fills holes.

For bounded surface observations, the owner freezes the LiDAR endpoint Z
of each highest sensor-occupied cell in container coordinates. The separate
`read_measured_top` page uses the same handle, acquisition identity and
validity generation as `read_surface`. Index order is y * nx + x.
Even at unchanged log odds a new observation can change the measured height.
Cache the occupancy separately and read measurements from the current lease.
Store these values in confirmation metadata as `measured_top_z_container`.
The planning digest and the original ReadSurface wire layout are unchanged.

### Optional continuous elevation

`elevation_stats` is an optional observer YAML mapping with `enabled` (default
false), `history_scans` (16), `step_reset_m` (0.05), `max_age_ms` (1000)
and `consistency_band_m` (0.01). These are estimator settings only.
The observed C++ vertical profile sets `history_scans` to 256. The owner
and reader pin the same file digest.

For each acquisition average admitted endpoint heights per column at or
above its highest sensor-occupied voxel. For elevation alone, skip rays
whose downward vertical cosine is below 75% of the column's best. When
a scan's best cosine times 0.75 exceeds a positive previous best, replace
the old history with that scan. Ignore older samples. Raising or clearing
the highest occupied voxel resets history and quality before sampling.
A step strictly above the threshold restarts history and clears quality.
Reset and checkpoint restore discard all estimates. For count n capped at
`history_scans`, use weight w = 1/n, mean increment w × delta and population
variance (1 − w) × (old variance + w × delta²). After the cap this gives
exponential forgetting. An empty column has zero count, stamp and variance
and the absolute floor placeholder.

`/uld_occ_observer/read_elevation_stats_v1` (ReadElevationStatsV1) pages
the immutable snapshot under the same handle as cells, surface and cargo.
Read on every lease, including saturated hits at unchanged map revision.
`elevation_evidence_digest` is SHA-256 of all columns in y × nx + x order,
each encoded little-endian as float64 mean_z_container, int64 last_stamp_ns,
float32 var_z_m2 and uint32 scan_count. Validity is exactly nonzero count.
The owner accounts live arrays under store_tree_bytes, leased arrays and
digest under surface_cache_bytes and response storage under inflight_response_bytes.

Confirmation metadata retains raw `elevation_stats_v1`, its digest and a
separate `support_valid` mask. Reject a mismatch in observer identity,
validity generation, digest, native shape, origin or resolution. For each
estimate require an active sensor-occupied voxel in the same column. Check
the mean's cell first. Within `consistency_band_m` of a shared vertical
boundary, the immediately adjacent voxel across that boundary can also
supply the sensor hit. The mean must still agree with the highest sensor
voxel's vertical interval within the configured band. A clipped upper face
leaves the lower face at the voxel's grid boundary. Both band comparisons
are inclusive, allowing 1e-9 m for roundoff. Require age at most
`max_age_ms` relative to the lease acquisition watermark. Record rejected
columns by reason and digest in a DiscrepancyReceipt. This layer never
changes ray classification, measured tops, collision content or blocking.

### Measured top comparison

Post-release top coverage compares measured points in the top cell to the
expected plane. Without a measurement use the voxel upper face. Neither
comparison adds contact or changes collision geometry. Old captures without
measurement pages retain their original semantics.

Geometry commits use positive footprint-cell area and positive vertical overlap;
unknown columns remain unknown. Unoccupied gaps are not necessarily observed free.

Sim and hardware launch expose `cargo_map_resolution_m` (empty = config). One
resolved value is fed to mapper `resolution` and planner `floor_prior_resolution`.
Both parameters are read-only after declaration. Direct node launches may set
these at startup; an integrated launch must feed the same value. Actual received
surface maps carry and use their owner's resolution, not the floor-prior value.
Changing it requires a fresh map instance/epoch; no live regrid is provided.

The integrated hardware placement launch selects one owner using
`occupancy_backend=observer|grid_g` (default observer). It never creates both.
O receives immutable effective geometry/config bytes from
`luggage_mapping.configuration`; ComputePlacement and complete-operation prepare
use the shared `luggage_mapping.observer` reader and that owner's grid. A legacy
consumer resolution is only a consistency assertion, never a regrid. O readiness
requires accepted sensor rays or an explicit initial-empty transaction as defined
in real_scenario.md; launch alone does not certify free space. G's separate snapshot adapter remains behind the same placement
surface/volume evidence boundary. This selection does not by itself qualify the
legacy selector or a complete-operation execution client for both backends.

Shared admission identities bind the backend and its lossless canonical epoch.
O epochs are uint64 integers or decimal strings in [0, 2**64-1]; G epochs are
full UUID strings (32 hex or dashed 8-4-4-4-12). G integers are not UUIDs. UUID
normalization preserves leading zeros and lowercases hex; O decimal leading
zeros carry no identity. Malformed declared identities raise EpochFormatError;
missing strings stay missing for the existing admission gate to reject. Legacy
undeclared-backend constructions retain their existing integer/string semantics.
This codec contract does not imply backend-neutral complete-operation execution.

Whole-operation provenance (`OperationMapSource` and `OperationMapSourceV2`)
binds `producer=observer|grid_g` to a canonical **string** epoch using that codec.
`PrepareJointOperationV2.expected_map_epoch` uses the same string encoding in
the configured backend. Source construction accepts legacy O integers, but stores
only the canonical string. Only the O adapter converts validated decimal strings
to its native uint64 RPC field; a G source cannot authorize an O query. Producer,
epoch, configuration and validity generation stay fixed across refresh. Original
acquisition/declaration stamps are never replaced by later query times.

Changing these existing wire fields requires rebuilding the complete closure and
all clients together. Historical uint64 CDRs must use their archived generated
message definitions/typesupport in a separate reader process; the new string
schema cannot decode them by name alone. This source contract does not yet qualify
G capture, initialization, execution or post-release adoption; those remain
backend adapter/lifecycle obligations.

G operation provenance is requested through `GetCargoMapSummaryV2.scene_revision`.
The owner binds `operation_source` under its transaction lock only for the exact
current full query identity, a VALID lifecycle and measured, confirmed, nonpending
acquisition. Ordinary summary requests leave that field empty and retain existing
old-token read semantics. A retained token cannot borrow newer lifecycle evidence.
The source keeps its actual acquisition stamp; qualification time is not a new
observation. G's configuration digest includes effective native grid/active mask,
expanded occupancy math, ray budget, confirmation/validity policy and the node's
actual input frame, height filter and selection window. An unused YAML argument
does not establish effective configuration. Reset preserves configuration while
rotating epoch/generation; a changed configuration requires a new owner/epoch.

`luggage_mapping.snapshot` owns MapSnapshot/MapVolume and the read-only
SnapshotPort contract; historical Observer names remain aliases. G's qualified
reader uses summary, FULL surface and all dense pages from one original token,
checks the complete query identity/native grid/acquisition age, and releases on
success, rejection or late acquisition. Expired tokens need no renewed lease;
unknown release failures remain observable. Dense pages export the owner's active
mask aligned with states; inactive remains unknown, never inferred free by a
consumer. G surface semantics remain its own projection. Exact content refresh
excludes fusion bookkeeping but still requires backend/configuration/epoch/
generation continuity and monotonic evidence. Query time never updates evidence
age. Production ComputePlacement consumes this shared snapshot; complete-operation
prepare uses the selected port for capture, content-current checks and final
certification, including pickup-view continuation. G preparation resolves
`cargo_map_resolution_m` once from the same deployment default/override; O uses
its frozen owner configuration. There is no topic/legacy-volume fallback in
complete preparation. Runtime and empty pickup-view dispatch use the same selected
port and refuse a prepared source from another backend before effects. Execution
refresh preserves original provenance and applies the existing native suffix
checks; post-release adoption requires actual later observed-top coverage, never
a planned-box map write. These source adapters do not qualify G initialization,
sensor ingress or whole-model execution. The explicit legacy topic-only Compute
mode is not full evidence.

Shared snapshot confirmation supplies the authoritative geometry descriptor and
usable inner dimensions required by placement admission. The shared surface/
volume binding helper checks O planning-content hashes and G's distinct full
query and voxel digests against their captured operation source; private-scene
consumers do not reinterpret a G snapshot as O or query newer identity metadata.

Qualified G summary acquisition pins the query and binds its simultaneous
lifecycle source in one Store transaction. Subsequent immutable summary and
page reads do not hold the write lock. An observation after binding may advance
the live owner without retroactively changing the returned source or rejecting
an otherwise retained read. Explicit requalification of an already old token
still refuses; reset, retention, age and execution content-refresh gates remain.

G placement dense pages resume the original surface token on every page, including
the first. No additional CURRENT acquisition or topic fallback may supply part of
that capture. These read contracts do not qualify G whole-operation execution or
declare unobserved space empty.

G dense query state/active planes are immutable derived data, materialized once
per retained full query identity and shared across tokens and pagination. Cache
construction uses a per-generation lock outside the registry transaction lock;
retirement/reset/unavailability removes that generation's cache root. Publication
reserves both byte planes for every retained generation before admitting memory.
Only materialization examines owner blocks; warm pages report zero examined work.
Cache hits never renew a token, change primary occupancy or refresh acquisition
time. Consumer bulk validation preserves the exact state and inactive-unknown
rules and exports the same immutable volume representation.

`luggage_mapping.regions` defines exact source-grid half-open integer cell
regions and immutable blocks. Blocks keep the original grid, explicit covered
bounds, source identity bytes, x-fastest states and active mask. They cannot be
passed as complete volumes. Reading outside a block's coverage refuses; it never
implies free space. Origins are container-absolute, including Z. No interpolation,
new spacing, radius heuristic or cross-revision merging is implied.

O's leased reader paginates an explicit region from local cursor zero with the
same bounds and identity on every page. A complete production capture uses this
same reader over the full grid and retains surface/volume agreement checks.
The lease owner remains responsible for acquisition/freshness/release. O wire
out-of-domain state 3 becomes unknown plus inactive in the shared block. G can
produce the same representation by slicing an already admitted frozen volume;
its GetCargoVolumeV2 still transfers the entire grid. That adapter saves no
initial network traffic. Candidate-specific staged reads are not enabled yet;
final full-model trajectory certification continues to require the full volume.

Deployment accepts 0.005 through 0.05 m, finite. Allocation and volume transport
share MAX_VOLUME_CELLS=8,000,000. Counts are validated before buffers are allocated;
an excessive grid is refused rather than silently coarsened. 1cm on the current
1.49x1.97x1.48m hull AABB is 4,344,244 voxels. The prior's separate private-obstacle
count budget is unchanged: admitting a map does not guarantee admission of its
expanded private scene.

OccupancyMapStore.apply_update remains the sole production mutation entry point;
node adapters retain runtime admission, expected snapshot and verification gates.
The mapper owns compact buffers. Projection helpers only read them and return
fresh detached data; snapshot construction reuses one projection for its two
representations. Resolution, dimensions and geometry participate in the existing
content digest; they cannot be changed while a snapshot/route is in use.

The scalar hull kernel remains authoritative. The optimized mask evaluates its
YZ slice and independent closed X faces; any additional caller predicate still
runs on every eligible cell. Surface/source/semantic label projections preserve
legacy ties and inactive-cell handling, and must match scalar behavioural oracles.

Examples (restart to apply):

```bash
ros2 launch luggage_gazebo sim_world.launch.py cargo_map_resolution_m:=0.01
ros2 launch luggage_gazebo sim_world.launch.py cargo_map_resolution_m:=0.05
ros2 launch luggage_planning hardware_pick.launch.py cargo_map_resolution_m:=0.02
```

`ros2 param set /cargo_volume_mapper resolution 0.02` is deliberately refused;
startup `--ros-args -p resolution:=0.02` remains available for a standalone node.
The geometry API can instantiate small coarse grids for offline legacy tests;
its finite-positive and allocation-budget validation is independent of deployment
range validation. No box clearance or Attachment uncertainty changes follow from
a grid-resolution change.

OCC sensor input preparation is private to the Store integration path, after
acquisition-stamped TF into container_link. `cargo_occ_input` owns finite/height
filtering and exact hull hit cropping before downsampling. The public cargo
cloud and pick top estimator are never cropped. The existing floor+5cm policy
is passed as `MapUpdate.minimum_z` and participates in operation identity; the
node does not apply a second filter. Batched geometry uses the normalized hull,
not an independent ROI configuration.

Hit and ray streams are separate: ray downsampling and budget retain the old
uncropped order, whereas only interior hit points become occupied/confirm cargo.
Ray loops skip exterior AABB intervals while retaining original t=k/steps and
active-mask checks. Closed-face/terminal-band depth rules remain unchanged.
`preprocess_counts` and `preprocess_timings` are returned in Store details.
Reading a revision must use `map_revision`; calling full `stats()` also scans
frontiers and is not appropriate in the hot integration path.

OCC query indexes are derived state owned by OccupancyMapStore. Mapper mutation
boundaries only record first-old/final-new evidence; primary buffers, fusion,
ray ordering, shadow restoration, commits and revisions retain their semantics.
The store applies net deltas before publication. Published status_bundle pairs
the immutable map snapshot with counts/frontier membership of that exact identity.
Hot summary reads visit zero voxels and never acquire the update transaction lock.
The b33dda91 vectorized frontier count remains the unindexed mapper fallback;
legacy enumeration retains ix/iy/iz order. Scalar enumeration is retained as an
offline oracle. Index failure preserves the primary fact and publishes
QUERY_INDEX_UNAVAILABLE; an explicit reset can rebuild the derived state.

Read-only block queries (index schema 1)
---------------------------------------

`store.acquire_query_snapshot(expected_identity=None)` opens a five-second
monotonic-wall-time handle to the current published bundle. Expected identity
may be the existing three legs, or all five `(epoch, revision, content_digest,
voxel_digest, index_schema_version)`; CURRENT/None selects the current bundle.
The newest and previous query generations are retained, plus older generations
pinned by live same-epoch handles within the existing memory budget. Publication
does not revoke a live handle merely because two newer generations arrive.
Closing or expiry reclaims otherwise unneeded history and dense-cache roots.
Reads, resumes and publications never renew the original five-second deadline.
An old handle expires explicitly on epoch reset, token expiry or close. Query handle
lifecycle uses a short registry lock independent of the write transaction lock.
The registry publishes its data and the paired legacy snapshot/summary together.

Python errors are `QueryError` with a stable `reason`; successful results are
frozen DTOs with identity, layout, completeness, work counts and elapsed time.
`summary`, `get_cell`, `query_cells`, `query_frontiers`, `count_frontiers`, and
`query_instance` never reference the mutable mapper. Regions are finite
container_link AABBs, half-open, selecting active cells by strictly positive
volume intersection. Pages default to 1024, cap at 4096, and sort by flat index.
Cursors bind query parameters and full identity using an HMAC; retrying the same
cursor returns the same page while its generation remains pinned. Incomplete
pages carry a cursor; empty successful complete pages mean no match.

Sensor instance keys require an explicit `legacy:<epoch>` namespace because the
existing observation protocol supplies no reliable producer session. Geometry
instance membership uses only a real box_id supplied on an actually added
commit, retaining overlapping memberships independently. Missing or ambiguous
identity returns INSTANCE_BINDING_MISSING; ledger positions never become box IDs.
Removed known box IDs remain queryable as empty for that epoch. No binding is
written back into the old ledger or shadow. Reset invalidates prior-epoch keys.

The index owner keeps canonical evidence blocks for incremental hashes. Published
query generations hold compact immutable cell records, block counts, and reverse
membership indexes, sharing unchanged blocks. Canonical evidence includes live
log-odds, locks and sensor shadow without migrating their primary storage. The
new voxel digest also binds publication provenance omitted by the old digest,
so a pinned handle cannot silently switch acquisition/confirmation metadata.
The legacy content_digest remains unchanged. Arrays exposed from index blocks
are backed by immutable bytes. Registry sessions are bounded to 128 and retained
index/history data to a conservatively charged 512MiB. Resource refusal rejects
new query sessions and preserves already admitted old results; physical facts
still commit, and an explicit reset rebuilds failed current derived indexes.
RSS and retained-size estimates must still be measured in acceptance workloads.

The existing legacy known_ratio row exports have a mutable-row alias. New query
generations detach and tuple-freeze those rows in their metadata record; they do
not inherit that legacy alias or change existing public read values/types.

## Initial condition and LiDAR input

`initialize_empty` is an explicit, once-per-owner-lifetime transaction. It starts
a new epoch, records declaration ID/authority/time and leaves sensor counter/time
zero. Active hull cells are declared free in immutable source blocks, separately
from the sensor probability tree. Real first hits override the declaration
without artificial miss accumulation. Reset removes it; it does not reinitialize
free space. ReadCells evidence_sources distinguishes unknown, sensor, and initial
free. Snapshot and operation-source identities retain the declaration provenance.
A declaration-only lease is an initial condition rather than an acquisition-age
claim. After sensor integration, the explicit static/dynamic reader policy above
applies equally to O and G. Complete-operation production enables static mode;
generic readers default to dynamic mode.

The same O writer may subscribe separately to optical and LiDAR XYZ clouds.
LiDAR keeps its physical acquisition frame, uses acquisition-stamped TF, rejects
nonfinite/zero returns, and bypasses optical-Z filtering; unreturned/missing rays
do not establish free space. The operation adapter admits only scans covered by
the existing stationary joint gate. It does not implement moving-scan deskew or
new robot self segmentation. Actual returns from self/scene are not silently
erased. Both modalities share the owner grid/config and retain distinct sensor
IDs and receipts. This source/interface support is not a full-cycle validation.

## Calibrated LiDAR structure terminals

The optional LiDAR preprocessing path uses `lidar_structure.StructureAssociation`
with measured identified-empty-patch calibration bound to ULD geometry hash,
sensor frame and mount identity. Calibration positions, normals, plane offset
and spatial bounds are container-absolute; range/incidence/patch coverage is
empirical, never an absolute accuracy or thin-obstacle detection guarantee.
Uncalibrated/ambiguous/out-of-coverage points keep ordinary hit semantics.

The additive PointCloud2 UINT8 `structure_terminal` field is per original point:
zero is an ordinary obstacle endpoint, one is a calibrated static structure ray
terminal. The self mask preserves this field. O retains exact XYZ and casts the
same free ray up to that endpoint, suppressing only the occupied update for that
point. It never forcibly clears the terminal cell or any cell behind it. Static
ULD planning collision geometry remains authoritative. RGB-D has unchanged hit
semantics. This does not change native source resolution or authorize historical
occupied-cell deletion. A measured patch/calibration is required before enabling
`operation_lidar_structure_calibration_file`; missing calibration retains hits.
`config/observer.yaml` `cargo_support_z_max_m` is a separate container-absolute
ceiling cut for lidar only. An endpoint at or above that Z is labeled as a
structure terminal after the acquisition transform, so the column support
falls below it. Omit the key to retain those hits as cargo. The installed
file sets 2.0 m, under the 2.117 m shell and the measured 2.07–2.117 m
return cluster.

## O Depth fingerprint CPU contract

O retry fingerprints retain the original classic-locale, defaultfloat precision17
text encoding, including point order, transform, stamp, epoch, quoted identities,
modality and optional structure labels. Dense point coordinates use bounded
`to_chars` conversion with explicit general precision17; this is a CPU formatting
change, not point rounding, quantization, downsampling or a new identity schema.
The small metadata prefix retains its existing stream encoding. Independent
legacy-encoder parity, retry/conflict and checkpoint digest controls must accompany
changes to this module. All original rays, cell evidence, map clocks, queue bounds
and collision representations remain the consumers' existing authorities.

## Experimental versioned cargo constraints (2026-12-02)

`operation_search_mode=canonical` selects the O-owned phase geometry protocol.
`ApplyCargoGeometry` performs an epoch/configuration-bound compare-and-swap with
an idempotent event ID. `ReadCargoGeometry` reads exact object records through
the same immutable handle as surface/cells. A pending release blocks another
preparation. Map and MoveIt publication may have an intermediate state; every
new preparation checks the exact version and shape of both representations and
refuses that state. No separate mutable map is introduced.

If MoveIt commits finalization but its reply is lost, the same operation may
reconcile its saved retained transaction. The pickup alias must be absent;
the unique placed object, metadata, version, transform and shape must exactly
match. Repeating the O event must still succeed for the current epoch/version.
Only then is local finalization acknowledged. This does not release durable
operation ownership, repeat a release command or count a second placement.

The original sensor tree is retained. Snapshot composition marks formerly
known-free cells intersecting the canonical object as occupied/source 5
(`cargo_model`). Unknown stays unknown; sensor hits keep their source. Source 5
never counts as sensor-known top coverage or measured support. New rays cannot
remove the object record. A composite consumer may remove the voxel projection
only after validating its exact object constraints, which it checks without a
second inflation. Sensor and unknown obstacles retain their existing policies.
A bare grid consumer still sees the conservative blocking projection. The
planning content hash includes the exact records and their versions.

Object identity, measurement identity, nominal geometry and phase collision
geometry remain distinct named fields. Cargo poses and grid origin are
container-absolute; box dimensions are sizes. MoveIt receives the same bound
transformed through the frozen active scene. The running release can alias its
unique cargo ID to its owned pickup ID for the existing scoped contact policy;
other planning cannot use that alias. A current measured attachment supplies
the release bound; it is never rebuilt from inflated dimensions.

Unsupported state operations fail closed: checkpoint with registered cargo and
restore over registered cargo currently refuse instead of silently losing
constraints. Reset revokes the owner epoch and cargo records; a surviving
canonical MoveIt object then prevents preparation until the scene is reconciled.
The writer bounds records to 32 KiB each, 128 objects and 1024 events per epoch.
This protocol is experimental; it does not itself qualify a smaller settled box.

Settled-bound proposals may subtract proven clear space from the retained
bound. A complete post-settle receipt interval supplies temporal evidence;
Spatial sources separately bind explicit sensor/TF full-cell error bounds to
all contributing sensor identities and epoch/configuration/scene/time inputs.
The legacy `SpatialFreeErrorModel` requires hash-checked calibration artifacts;
artifact integrity alone does not establish calibration accuracy. The approved
`engineering_assumption` policy instead explicitly declares a combined XYZ
container-frame +/-0.01m observation bound and binds each current snapshot and
receipt window. It is not calibration and cannot set a calibration-pass flag.
Both environments use the same installed policy. Simultaneously supplying both
sources is refused. No collision margin, voxel size or implicit zero-error
default substitutes for an explicit source. Missing evidence retains the old
shape. The carried envelope's size/yaw/position model is not replaced.

The implementation erodes the union of eligible newly sensor-free cells by
the supplied error bound, encloses every remaining possible point of the old
box, and independently verifies all six removed slabs. Unknown, old unchanged
free, inactive and out-of-grid volume cannot be removed. Model-projected cells
retain a separate same-lease list of underlying sensor-free indices for this
proof; planners still see them blocked. A settled CAS additionally requires the
exact map revision used by the proof. A newer map rejects this optional update
and retains the prior bound. A post-CAS scene publication failure blocks further
planning. Proof generation shares the existing execution deadline and never
requests an observation motion.

The operation preparation entrypoint resolves `canonical_phase_geometry` once
alongside the search mode and passes the resolved value to its map adapter.
Execution resolves the same launch parameter in the adapter because it has no
search-policy selector. A second ROS parameter declaration is a startup defect;
readiness rehearsals exercise both the old and canonical configurations before
any scored preparation request.

## Cargo state receiver and restart ownership (2026-12-02)

New writes use ApplyCargoStateV2. The original ApplyCargoGeometry endpoint
refuses CARGO_STATE_V2_REQUIRED; archived v1 placed records remain readable.
The receiver recomputes the complete state digest (pose/frame included) and the
phase geometry digest from exact payload bytes, binds the operation ID to the
unique cargo ID, and compares the previous complete state. Retention cannot
change nominal pose, uncertainty ledger or collision shape.

Optional shrink retains its Python proposal and slab proof, but additionally
requires receiver-owned fresh free-transition stamps. O tracks transitions only
while cargo exists; absent/old evidence cannot qualify. Native verification uses
the approved combined XYZ 1cm engineering bound, whole-cell erosion and all six
removed slabs; other spatial policies are not automatically promoted. Explicit
pre-commit proof refusal retains the prior verified projection. Transport
uncertainty blocks until reconciled. Neither model writes nor reconciliation
change observed revision or erase sensor hits.

InitializeEmpty refuses an already observed map or registered cargo. Reset and
restore refuse active cargo. This iteration does not add O persistence or a
clear-container protocol. Losing the O epoch prevents automatic recovery.

The existing operation journal persists intent, O commit and verified MoveIt
projection. Startup performs one bounded reconciliation attempt when fresh
payload status is available; /joint_operation/reconcile_cargo_state permits a
bounded retry. Original O authority, unchanged scene transform, persisted
controller terminal evidence, current stillness and fresh no-load status are
required. Reconciliation never sends motion/vacuum, clears execution ownership
or counts a loaded box. If execution was incomplete, it remains blocked even
when projection repair succeeds. Repository writers use object-scoped diffs;
this is not ROS authentication, and full scene validation still detects foreign
writers. Desired slot and FK-derived release target remain distinct; no actual
settled-pose estimator or additional observation motion is introduced.

Every O map capture checks the cargo records through its same lease, even in
legacy mode. A legacy consumer encountering registered canonical cargo refuses
rather than silently dropping object identity. Empty-cargo legacy behavior is
unchanged.
