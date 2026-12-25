# Container observation and spatial priors

P1–P3 share the existing O map and its single preparation/execution consumers.
They do not create a second occupancy owner. The convex usable hull, deployed
structure, sensor evidence and verified empty-region authority have distinct
roles. Unknown stays unknown without a current, explicitly sourced authority.

| Responsibility | Owner | Output / consumer |
|---|---|---|
| P1 qualify a candidate's unknown blocker | `joint_operation/placement_admission.py` | Request/map/candidate-bound need in preparation trace |
| P1 budget, gain and stop policy | `joint_operation/container_observation.py` | One bounded pre-pick observation decision; fresh preparation |
| P1 motion/transport adapter | `luggage_sim_runtime/operation_container_observation.py` | Existing collision-aware IK and full-arm guarded MoveGroup |
| Shared predicted visibility / eye sampling | `luggage_planning/geometry/observation_*` | Ranking only; actual sensors update O |
| P2 validate entry survey / manage authority | `uld_occ_observer/verified_empty*` | Partial verified-free overlay and authority digest |
| P3 validate/project structural geometry | `luggage_description/container_structure.py` and O configuration loader | Immutable structural occupied cells |
| Compose and publish spatial evidence | O `ObservationStore` | One leased surface/volume pair for placement and full-arm collision |

## Entry survey: once per empty ULD, before loading

The explicit entry-survey policy performs one bounded survey after
readiness and operator start, before any spawn, detection/Prepare or carry.
It supersedes reactive ULD exploration for that loading session: configured
`max_container_view_jobs` must be zero. Pickup perception recovery and ordinary
post-placement observation remain separate. There is no observation retry after
a carry collision refusal.

Coverage is computed in `luggage_mapping.entry_coverage` from every active cell
of a complete, identity-bound surface/volume lease. Sensor free/occupied,
immutable structural occupied and currently authorized verified-free cells
count as known. Legacy declared-free cells do not. The historical `uld_entry_survey_v1` gate requires **zero
unconfirmed active cells across the entire usable interior**. The current
`uld_entry_survey_v2` completes the bounded procedure on a valid identity-bound
final snapshot with actual in-domain sensor evidence, even with unknown cells.
It permits Prepare only: unknown remains blocked by placement, payload,
whole-arm release/retreat and current-map certification. Neither a sampled
lattice nor a coverage percentage grants motion permission. Known occupied
cells count as surveyed, not as usable space. Coverage is neither proof that
the ULD is empty nor a carry/path permission.

`luggage_sim_runtime.entry_survey` owns a ROS-free bounded scheduler;
`operation_entry_survey` adapts existing O leases/P2 authority and guarded motion.
`entry_view_intent` ranks a bounded outside-aperture pool by predicted
remaining-unknown gain, then measured joint travel, then fixed pool order.
The entry-only pool samples three halving levels of calibrated standoff, three
lateral positions spanning the aperture width and three heights spanning its
central half (27 proposals). These are search samples, not new clearances.
The scheduler still permits at most four actual view attempts, each selected
proposal once. Prediction samples actual remaining unknown cells before
decimation so thin shadows are not lost to a domain lattice. Legacy startup
and reactive-view pools remain unchanged. The
ranking first computes a cheap gain upper bound with the same sensor FK,
aperture, FOV and public boxes, then checks own-robot mesh occlusion only while
a proposal can beat the best fully scored result. This preserves the full-score
ordering while avoiding 27 expensive mesh predictions. Coarse/fine scores and
the exact measured joint seed are archived before native IK.
The
existing bounded prediction sample is ranking only. Actual full-volume captures
measure gain and determine completion. Without an initial snapshot, baseline
is attempted once. Each selected intent receives one native IK and at most one
MoveGroup action; no automatic target retry. A definite pre-motion IK refusal
may advance the pool. Uncertain action/transport or identity failures stop.

The experimental config permits at most four views, a600s total deadline and
a120s return/final-check reserve; each view has at most120s within that same
deadline. Existing shorter RPC/IK/motion caps remain. This bounds an experiment,
not a production latency requirement. Return to pickup happens once after the
survey, followed by a fresh complete capture. V1 incomplete coverage raises
`ENTRY_SURVEY_INCOMPLETE` with zero Prepare calls. V2 keeps `coverage.complete`
false on partial maps and records `survey_completed=true`; no in-domain sensor
cells raises `ENTRY_SURVEY_NO_OBSERVED_CELLS`. Both versions require return and
fresh final capture and preserve identity, evidence rollback and motion errors. `--entry-survey-only` stops
there even on success and reports product `not_evaluated`.

An independent valid P2 record may supplement sensor blind regions using the
existing owner service after actual observation begins. A survey does not
manufacture a record or derive deployment geometry from simulator meshes.
Record expiry and session identity remain enforced. New ULD arrival, owner
restart, changed pose/calibration or external disturbance requires a new entry
session; external changes must be signalled to the owner, not assumed detectable.
Within a loading session, sensor updates and release invalidation continue;
every Prepare and execution recertification still reads current evidence.

## P1: before pickup, after qualified refusal

`SEARCH_INCOMPLETE` alone never authorizes movement. On an actual candidate's
unknown refusal, a diagnostic probe uses the same nominal/rotated voxel
intersection routines and checks the remaining known gates, including release
hull and occupied obstacles. Only unknown as the remaining geometric blocker
can issue a need. This is not proof that the robot can execute that candidate.
The probe cannot issue a plan, alter a grid, lower a threshold or discard an
occupied cell. At most four needs and 65,536 exact unknown keys per need are
retained; truncation disables the need. These are compute limits, not safety
parameters. The policy fails closed on missing source/request/candidate identity.

Recovery is explicitly enabled with `max_container_view_jobs` in the existing
`pickup_view_recovery_v1` configuration (default zero). Each job reserves two
of `max_extra_view_motions`: one outbound observation and one pickup return.
Pickup recovery shares the same task ID, monotonic deadline and total motion
allowance. New preparation IDs or detector generations cannot renew it. The
adapter refuses if the cycle has not established terminal empty-arm state.

One of the existing four aperture-eye proposals is aimed and ranked against
the bound unknown ROI. Prediction samples at most 1,200 keys; actual gain uses
the complete need. Exactly one selected goal goes through collision-aware IK
and the existing full-arm route guard, which blocks the entire unknown ULD
interior and adds the same measured pickup box as a request-local obstacle
for both outbound and return motion. Spawn geometry is never used. A guard/planner refusal stops; there is no hidden alternative-view
retry. Same-authority map revisions may advance; epoch/configuration/prior
identity changes invalidate the need. Only actual sensor acquisition progress
and unknown-to-free/occupied changes in the ROI count as gain. No gain stops
recovery after the reserved pickup return. A changed pickup box stops it too.
Successful observation requires fresh detection, a new pinned map and a new
Prepare request; an old candidate/certificate is never revived.

P1's transport adapter records the complete selected need/ROI and the shared
absolute deadline before motion. Each outbound/return dispatch records its
reserved allowance and terminal result, including guard refusals. These are
boundary diagnostics, not proof of executed joint travel; use the existing
MoveGroup goals/results and snapshot page captures for that verification.

## P2: partial entry verification

`verified_empty_region_v1` binds a verification ID, ULD instance, hull hash,
structural-model hash, scene revision, calibration hash, source artifact hash,
verifier, source kind (`survey` or `operator_and_scan`), ROS acquisition/expiry
times, container-absolute bounds and nonnegative measurement uncertainty.
Uncertainty erodes the clear region. Only complete active grid cells inside it
are eligible. A bare operator label without scan provenance is insufficient.

The owner requires an actual observed session and a configured structural
model plus scene/calibration identity. Applying a record never resets the map,
rewrites sensor data or increments observation evidence. Current sensor
occupied/free values win over a verified-free prior; immutable structure wins
last. Repeating an active identical ID is idempotent; conflicting or inactive
IDs cannot renew authority. Expiry, clock rollback or explicit revocation removes
authority. Partial disturbance invalidation removes only intersecting prior
cells; the invalidated cells cannot be reauthorized within the same epoch by
replaying a record. A new survey after disturbance currently requires a new
map session. History is bounded to 1,024 IDs (64 active records).

After acknowledged physical release the runtime invalidates the conservative
released-payload bounds through the map owner. The target only withdraws clear
space; it never creates sensor occupied evidence. Unknown revealed by withdrawal
must be checked by the remaining-leg native validator. Refresh may consume a
changed authority digest under the same epoch/configuration only for a fresh
native check; original issuance and preparation identities remain immutable.
A failed revocation does not undo the acknowledged physical release flag.
External disturbance must use the same owner invalidation service; no automatic
claim of detecting every physical disturbance is made.

Before granting P2 authority the ROS owner atomically writes/fsyncs its bounded
verification-ID journal. Configure `verification_history_file` to a durable,
instance-owned path outside the install/evidence freeze; missing/unwritable
storage refuses authorization. A process lock prevents concurrent owners of
one journal. Startup imports tombstones only, so a crash before a checkpoint
cannot resurrect an old survey. Do not delete the journal to renew permission.
The ROS-free CLI is an explicitly ephemeral/replay tool; its restart history
requires the explicit checkpoint interface.

Checkpoints preserve sensor data and verification history/tombstones, but never
restore active verification authority. Restart/reset invalidates all such
permissions; a replayed old ID cannot silently enable them again.

## P3: structure is not the convex hull or cargo support

Deploy authoritative CAD/metrology as `uld_structure_v1`: oriented boxes in
container-absolute metres, bounded source uncertainty and ULD/source identities.
The pure exporter projects them onto the exact configured O grid using
conservative box/voxel intersection. Metrology uncertainty enlarges each source
box once. Existing O obstacle margins remain separate and unchanged. The
configuration pins the exported file SHA; the projection/model identity joins
the configuration digest. Runtime consumes that one reviewed projection, rather
than recomputing a geometry per candidate. Changed inputs require a new owner
configuration/session and fresh plans.

Structural cells are immutable occupied evidence. Sensor misses, legacy empty
declarations and verified clear regions cannot erase them. Both placement
volume checks and full-arm private collision scenes read those same cells.
They are excluded from cargo top-height/support calculation and sensor-known
counts. Verified-free cells likewise never claim sensor coverage. ReadCells
source codes are 0 unknown/inactive, 1 sensor, 2 legacy declaration, 3 structure,
4 verified empty. Surface free columns with prior contributions carry
`verified_geometry`, not `sensor`, confidence. Observation revision and last
sensor stamp change only with actual integration.

## Deployment and compatibility

The simulation observer loads `airport_container_real.structure.json` from
`luggage_description/config` only for `scene_tf_deploy_update.yaml` with
`gazebo.container_model` set to `airport_container_real`. Launch verifies the
pinned file digest and the owner stages the projection beside its immutable
geometry and observer YAML. Hardware requires a measured registration for
each docking. Simulator meshes and ideal boxes cannot authorize a prior.

To reproduce the model, source the workspace and run
`/usr/bin/python3 src/luggage_description/scripts/derive_airport_structure.py`.
The input is the original `src/pointcloud/realcontainer.STL`, SHA-256
`845e164518dcd4ee0ee0463e92fda2eaf90b4adb9e59934a80236bee5834f135`.
The exporter anchors the bottom rectangle before and after the configured
CAD rotation. It bounds the extrusions including their slots, separates the
folded sheet from its return, and allows 1 µm for rounding. The model covers
members entering the 0.520–2.000 m cargo band. It retains their full height
and excludes overhead-only rails and headers starting at 2.077 m.

At 20 mm resolution the registered hull starts at (−0.745, −0.985, 0.530) m.
The projection occupies 7,473 active cells. The right jamb crosses rows 69
and 70 at column 0. Its second flange also enters row 71 at y ≈ 0.446 m,
as shown by CAD vertices at both ends of the extrusion. The rear centre rib
occupies columns 73–74 and rows 46–48. Placement reads these cells through
the same occupied-volume checks as sensor obstacles.

For a separately registered deployment, follow these steps.

1. Export the current hull with the existing geometry exporter.
2. Write the measured/CAD structural record; run
   `python3 -m luggage_description.container_structure --model MODEL.json --geometry GEOMETRY.yaml --resolution-m RESOLUTION --out STRUCTURE_GRID.json`.
3. In O configuration set paired `structure_file`/`structure_sha256`. Relative
   paths resolve against the config file. P2 additionally requires paired
   `scene_revision`/`calibration_sha256` and a durable `verification_history_file`. Missing or corrupt configured files
   refuse startup, rather than falling back to an empty structure.
4. Supply the surveyed partial record to the installed simulation adapter with
   `--map-initialization verified-empty --verified-empty-record RECORD.json`.
   It first qualifies actual ULD observation, then applies the record without
   resetting evidence. The runner archives and hashes its exact input.

SnapshotIdentity, ReadSurface and OperationMapSourceV2 carry added provenance
fields in this change; this changes ROS CDR layout. Rebuild the dependency
closure together and freeze a new identity before live evaluation. Historical
CDR is decoded with its bound archived IDL/build, not the new generated types.
Old source records without optional authority retain empty authority, but
nonempty authority cannot be sent through an old generated message.

The implementation controls do not establish observation benefit, three-box
success, density, capacity or reliability in deployment. Those require a new
frozen live evaluation; earlier FAIL/not_evaluated results remain unchanged.
