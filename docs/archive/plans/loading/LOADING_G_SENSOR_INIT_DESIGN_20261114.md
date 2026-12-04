# Next G sensor/init work -- design, not dispatched

Base ac45f3b7; parent LOADING-TOLERANCE-GO-20261113. Owner eng/codex/gpt-6.
Read-only preparation while O generation2 runs; no product changes. O remains
first; freeze exact implementation plan/revision after current failure or success
is classified. This is not G readiness or a measured G failure claim.

## Source-established gaps

- Common map-port Prepare/runtime/view adapters are implemented and qualified.
  Native resolution is already configurable through cargo_map_resolution_m;
  G UUID identity is preserved. Do not reimplement these completed parts.
- Actual operation_launch.py and sim driver still select O explicitly.
- cargo_volume_mapper_node consumes semantic cargo points through a confirmed
  IntegrateCargoView transaction. Its full-depth channel is parked because it
  formerly bypassed OccupancyMapStore.apply_update. Re-enable by transaction,
  never by direct node-to-mapper mutation.
- G source_for_snapshot/evaluate_valid currently require measured acquisition
  and positive acquisition time. Initial-empty declaration requires separate
  provenance/state transition, never a forged sensor stamp.
- Existing OperationMapSourceV2 already has initialization_id, declared_by and
  initialization_stamp_ns; O InitializeEmpty uses uint64 epoch and cannot
  losslessly serve G's UUID. Prefer shared producer-aware source adapter over
  duplicating v1/v2/v3 task interfaces. Exact initialization wire must be frozen
  after inspecting lifecycle/query consumers.
- G full-depth ray integration differs from legacy semantic IntegrateCargoView;
  keep legacy instance/commit functionality compatible. O/G need equivalent
  physical input and output contracts, not identical probabilistic fusion math.

## Order and module boundaries

1. Common physical observation preparation: reuse existing stationary RGB-D
   /luggage/observation/optical_points and LiDAR /luggage/observation/lidar_points
   after full-model self-mask. Preserve acquisition stamp/frame, sensor modality,
   actual ray origin, measured range, terminal classification and mask receipt.
   TF is acquisition-stamped into container_link; RGB-D optical-Z filtering and
   LiDAR finite/nonzero XYZ admission must remain distinct; the O owner does not
   apply optical near/far limits to LiDAR (verified by the native input probe in
   g_physical_semantics). Missing rays never
   clear space. Calibrated structure terminals may suppress only the associated
   endpoint hit; no broad unknown/floor erasure. No observed box identity inferred
   from planned geometry. Extract cohesive input adapter rather than expanding
   cargo_volume_mapper_node into another god node.
2. G transactional physical-ray ingress: MapUpdate/apply_update owns new mutation,
   dedup/conflict identity, lock, index/projection/snapshot and lifecycle recording.
   Keep both full rays and semantic cargo integration explicit, so floor+5cm
   semantic filter is not silently applied to full ULD free-space evidence.
   Decide full-ray policy from physical semantics/analytical cases, not simulator
   box-size residuals. Do not change hit/miss/terminal fusion thresholds merely
   to resemble O outputs. Record selected/accepted/dropped rays, origin/TF,
   query generation, source content and timings.
3. Explicit empty init: once per owner lifetime, expected producer/epoch/config/
   geometry, declaration id/authority/time; retry same content idempotent,
   conflicting content refused, reset removes declaration without declaring new
   free space. Separate declaration layer from sensor probability so first real
   hit is not forced to undo fabricated misses. Sensor counter/time remain zero
   until actual integration. All source/surface/dense/cell projections reflect
   same immutable active native grid; observed evidence overrides declaration.
4. Exclusive selected launch and sim-driver ports: one backend controls
   initialization, source status, ComputePlacement, preparation, execution,
   release observation and next-box consumption. Shared sensor adapters stay
   identical; backend service names and epochs remain native behind narrow
   ports. No fallback to a second mapper or surface-only placement.
5. New installed full-model G floor/floor/stack finite job, then mixed inputs,
   continuous update/query measurement and real bag repeatability.

## Functional workload to freeze before dispatch

Analytical native-grid cases at .01/.02/.05m, transformed nontrivial origins,
RGB-D optical and LiDAR oblique/negative-Z returns: interior hit/free prefix,
endpoint outside hull with ray crossing interior, missing/nonfinite/zero return,
exact half-open voxel boundary, acquisition TF missing/mismatch, moving scan
refusal under current stationary-only support, identical timestamp retry and
conflicting payload, calibrated structure endpoint and self-mask receipt. Exact
expected native active/unknown/free/occupied cells and source times must be
written per case; zero implicit coarsening and zero outside-authority writes.

Initialization workload: first declaration, same-id retry, same-id conflict,
second-id refusal, wrong epoch/model/config/authority, reset removes declaration,
first sensor hit overrides declaration, repeated measurement without content
change, true content change, historical frozen snapshot immutability, G UUID
source wire round trip, no artificial sensor counter/time.

ROS/lifecycle workload: actual G Store and generated requests, captured source
through ComputePlacement/Prepare/runtime; content change requires original
trajectory recertification, backend/reset disagreement refuses before effects;
observed release/next acquisition required. Both1cm and2cm dense paging at
continuous acquisition must be measured before changing retention/TTL/ages.
No invented latency gate: first collect paging duration, updates during read,
retired-token incidence, peak bytes and complete/refused samples.

Build/source/install conformance must retain previous1277checks and add new
behavioral geometry/source/transaction gates; all zero failure/error/skip.
Whole-model G finite gate remains exactly3terminal COMPLETE/no retained payload,
physical floor/floor/stack, one explicit init, qualified Atlas all3, full unknown/
payload/ULD/controller gates, zero forbidden contacts, joinable capture, stable
source and zero residual processes. Missing units => not_evaluated. One finite
job makes no production success-rate/latency or sensor-accuracy claim.

## Evidence

Next dispatch must specify fresh docs/status/evidence path, exact revisions/dirty
baseline, commands, fixture cell oracles, bounded startup rehearsal,2GiB component/
4GiB sim caps, failure-triggered raw cloud+TF+joints/self-mask/source/query window,
full original-scene native paths and physics-only independent reference. Source
review does not authorize a scored G run yet.
