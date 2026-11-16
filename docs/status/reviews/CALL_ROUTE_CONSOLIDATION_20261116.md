# Call-route consolidation: measured progress

Branch: `refactor/packing-call-route-consolidation-20261116`.
Approved plan: `faef8b36`. Scope: O + Depth; G remains frozen.
Implementation and O/Depth three-box functional regression are complete at
`341f0cc3` / build08. This is not a claim of hardware qualification, complete
physical penetration measurement, Atlas efficacy or deletion of every old IDL.
Current interface/retirement inventory: `CALL_ROUTE_RETIREMENT_20261116.md`.

## Implemented

- `cffc2c23`: shared ROS-free AttachmentGeometry below planning and packing;
  compatibility imports preserve exact class identity and geometry digests.
- `a2fdf8ce`: actual-grasp release-enclosure admission on the pinned O volume,
  measured settled support, and geometry/map binding in ComputePlacementV2.
- `299bd2b6`: phased independent pickup, actual attached exit, certified retry
  joint motion, explicit release/holding, and legacy endpoint registration gates.
  The old G-only unloaded pickup certifier was removed from the waypoint node.

No geometry inflation magnitude, release gap, policy score, Atlas sampling or
perception estimator was tuned. No simulated measurements are declared hardware
accuracy bounds. Independent pickup cannot start a second packing orchestrator.

## Completed measurements

- Shared geometry/transport: 91 tests passed.
- Selected bound-admission/map-refresh/query regression: 82 tests passed.
- Preparation/entry regression: 119 tests passed.
- Phased pickup and related regression: 176 tests + 79 subtests passed.
  Counts overlap where files occur in multiple selections; do not sum them.
- build03: full production closure passed, no inputs changed during build.
- install03: 247 installed-runtime checks passed. New Build/IK generated fields
  and isolated planner imports were also checked from the installed prefix.
- One archived full deployment-model attached departure: actual native IK and
  timed certification passed in 3.38 s, with the existing scoped initial-support
  departure rule. No live map, controller, or hardware success is claimed.

Evidence root: `docs/status/evidence/call_route_consolidation/20261116/`.

## Frozen deep-placement replay (G4)

Each of 63 diagnosis03 cases ran once. diagnosis02 was excluded. Original
request bytes, rebuilt owner geometry, reconstructed O lease pages, response
bytes, individual old/new admission and native diagnostics are preserved in
`deep_replay01/`. All reconstructed envelopes agree with the original requests
within 1e-9; no geometry was shrunk or re-inflated. No native branch count changed.

| Box | Cases | Old nominal admission accepted | New admission accepted | Release enclosure outside hull | Enclosure overlaps O occupancy | Native local place branches exist |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 21 | 21 | 5 | 16 | 0 | 9 |
| 2 | 21 | 21 | 1 | 20 | 0 | 1 |
| 3 | 21 | 21 | 1 | 16 | 4 | 1 |

The three original09 successful controls remain admitted and locally feasible.
The 52 hull rejections and 4 occupied-volume rejections now happen before local
route search. This is a measured change in admission, not a measured throughput
or packing-capacity improvement. All 52 original native local failures remain
failures; IK misses are not relabelled as proven geometric unreachability.

Four box1 omitted cases have native local branches but fail the complete release
hull predicate. They are explicitly retained for review:
`box1_omitted02_contact0/1`, `box1_omitted03_contact0/1`. A local collision-free
branch does not establish the requested enclosure is wholly inside the usable
hull. No further relaxation was applied. These cases must stay visible when
judging how strict the placement contract should be.

## Historical open items before shared-service completion

- Independent Select/Probe adapters have not yet completed the shared O/core
  migration and their full legal/mismatched-input runtime matrix.
- Complete G2 cross-entry matrix and R1 live route census remain to finish.
- build04 full-model three-box integration passed; later shared-adapter extraction still needs its final integration check.
- Frozen G and old offline fixtures retain some legacy IDL/import dependencies;
  they are not proof of production endpoint registration or G certification.
- No hardware movement or hardware migration acceptance has been performed.

## Progress 2026-11-16: O shared diagnostics and launch profiles

The independent Select and Probe adapters now use the joint-operation O capture,
complete static scene, actual attached geometry and native planning ports. The
shared place-target conversion preserves existing release/clearance values.
Compute consumes explicit O obstacle margins from the same collision policy.
Complete map identity is carried in Select; Probe can pin a source or request a
fresh capture. Repeated observation IDs do not change content identity or renew
old evidence age. Frozen G is behind explicit compatibility registration.

Hardware packing has a separate launch entry, no startup action, and a receipt
for its full model/scene/O configuration. Independent pickup and read-only
planning have separate entries. Production does not register single-segment
execution or diagnostic Probe actions/services. No real hardware was launched.

- Selected shared-service regression: 273 passed (one xacro warning).
- Read-only planner core: 8 passed, including refusal of partial retreat results.
- Earlier failed fixture runs are preserved in `offline/`; they exposed missing
  fixture defaults/full geometry and the extracted payload module's missing ID
  import. No collision margin was relaxed to pass them.
- build05 regenerated Select/Probe IDL and passed with unchanged build inputs.
- Newer source refinements after build05 require a fresh build/install check.

### build04 whole-model observation/execution

`three_box01/manifest.json`: THREE_BOX_PASS; capture_complete=true; residuals=[];
owned teardown confirmed stopped. All three executions returned COMPLETE,
motion_terminal=true, may_have_payload=false. The audit preserves original CDR
and plan digests. No explicit stack task was sent.

| Box | Settled centre in container, m | Prepare wall s | Execute wall s |
|---|---|---:|---:|
| 1 | (0.005, 0.005, 0.65357) | 37.09 | 167.28 |
| 2 | (0.005, -0.505, 0.65357) | 47.14 | 194.97 |
| 3 | (0.205, -0.515, 0.91358) | 81.62 | 305.83 |

Third-box physical contacts include its body on the second box's upper rim,
consistent with the observed higher support. Captured pairs include no arm
contact; the first two ULD-mesh contacts have floor-level sampled coordinates.
Reference stream coverage and sampled contacts are not a hardware error bound
or proof of every possible penetration. Geometry-envelope coverage remains a
separate recorded issue. The third box's post-release view trajectory lasted
95.92 seconds; it is recorded as a throughput cost, not hidden by timing only
prepare. No policy ranking or sensor estimator was tuned.

Open acceptance remains G2's complete comparison matrix, R1 all-profile actual
endpoint census, R2 actual native legal/mismatch calls, and final-revision
integration/install checks. The implementation task remains open.

## Progress 2026-11-16 20:20: matrix and actual retained services

- G2: 96 parameterized entry units passed (16 contact transforms × six entries).
  Each unit has floor/upper safe and wall controls: 384 recorded comparisons;
  task-layer applicability is explicit, not an alteration of collision geometry.
  Actual `_placements`, candidate-bound gate, LatestMapFinalizer and pre-release
  OperationRuntimePorts were invoked. Refresh native certification uses an
  explicit spy here; these tests do not measure IK or physical coverage.
- R1 `route_profiles02/`: five sequential installed MotionPlannerNode profiles
  passed; actual server publisher ownership excludes action-client status
  subscriptions. Zero controller/vacuum calls. The first census's harness error
  is preserved in `route_profiles01/`.
- R2 `retained_services07/`: eight actual ROS requests passed: Compute, Select,
  loaded Probe, isolated Build named/debug; one legal and one mismatch per
  service. Real O C++ fixture owner, explicit empty initialization and full
  archived model/static scene; actual native endpoints/connection/certification.
  Legal wall costs were 1.66 / 4.11 / 1.62 / 1.80 s respectively, diagnostic
  measurements only. No sensors or hardware were claimed; zero effects.
  `isolated_native01/` separately covers the actual loaded-departure core.
- The actual Compute call exposed request-dependent O content digests. The
  original mismatch is preserved in `retained_services03/`. The O assembly now
  hashes grid/support/confidence/native states and geometry/configuration;
  request/acquisition identities remain lossless separate provenance. New
  behavioural tests cover independent reads, repeated observations without
  renewing old age, and occupied/unknown changes. No mapper fusion or perception
  threshold changed. Other retained_services01–06 issues were harness setup
  (parameter flattening, uninitialized validity identity, wire pose semantics,
  byte recorder and named-pose parameter override); original logs retained.
- Final focused contract selection: 202 passed, including G2 and phased pickup.
  Earlier test counts overlap. build07 compiled successfully but its receipt
  is invalid because test inputs changed during the build; it is not a stable
  integration artifact. A fresh stable build/install and final integration are
  still required. The task remains open.
- Read-only O Select rejects legacy instance/generation claims it cannot
  authenticate, validates actual attached geometry, and honors excluded path
  hashes. This does not create execution permission.


## Final functional result: build08 / 341f0cc3

`three_box02/manifest.json`: THREE_BOX_PASS, capture_complete=true,
replay_possible=true, missing=[], residuals_after=[]. The driver ran once on the
final stable artifact; the preceding build04 result is separate. All three
returned COMPLETE / OBSERVED_OPERATION_COMPLETE / motion_terminal=true /
may_have_payload=false. Final operation_state.active is null. Owned Gazebo and
bridges are stopped; the final process census is empty.

| Box | Measured W×D×H, m | Nominal settled centre, container absolute m | Prepare wall s | Execute wall s |
|---|---|---|---:|---:|
|1|0.49524×0.36917×0.24716|(0.005, 0.005, 0.65358)|35.34|231.23|
|2|0.49567×0.36478×0.24716|(0.005, -0.495, 0.65358)|59.83|147.51|
|3|0.49561×0.36908×0.24716|(0.165, -0.475, 0.91358)|43.45|224.39|

The third box naturally used higher support; no explicit stacking task was
sent. Exact nominal targets are distinct from measured settled poses. The
reference includes third-body / second-box upper-rim contacts, two floor-level
ULD/body contact pairs, and pickup-platform support. No arm contact pair was
recorded. Reference captures all observed pair/phase occurrences and bounded
coordinate examples, not full penetration depths: physical penetration
qualification is **not_evaluated**, not silently assigned zero. The prior
planning-envelope coverage issue stays recorded, without estimator tuning or a
relaxed acceptance threshold. This follows the user's functional/physical
separate-assessment decision; functional success is not hardware clearance.

### Acceptance accounting

| Gate | Evidence / actual scope |
|---|---|
|G1|16 complete transforms and transport/owner identity tests; shared-geometry regression 91 passed|
|G2|96 actual entry units passed; 384 safe/wall comparisons, 64 task-layer applicability exclusions explicit|
|G3|Independent hull/occupied/free/physical-support controls passed in bound-admission selection|
|G4|63 archived native requests once each; exact reconstructed enclosure, zero local branch-count changes|
|R1|Five actual installed endpoint profiles passed; final production graph also has one clock and no v1/single-segment fallback|
|R2|Eight actual ROS calls passed against real O fixture owner and native core; no controller/vacuum effects|
|R3|Phased incoming/exit/retry, DI0 refusal, holding and explicit release behavioral regressions passed; no hardware claim|
|M1|Content/provenance, refresh/reset and unknown-space regressions passed; actual independent-read digest bug preserved and fixed|
|I1|Stable build08 with changed_inputs=[]; 261 installed path/schema/resource checks passed; prior stale schema/fixture failures retained|
|E1 functional|Final artifact autonomous three-box pass, all terminal/no payload, complete evidence and teardown|
|E1 physical penetration / hardware|not_evaluated; bounded contact reference and known enclosure issue reported separately|

Final focused contracts: 202 passed. These overlap earlier selections and are
not summed. One functional run does not estimate per-box production reliability
or prove throughput/capacity gains. No Policy score, Atlas sampling, perception
estimator, uncertainty growth or release height was tuned.

### Remaining explicitly retained work

- Delete/retire old offline tool clients and legacy message-decoding fixtures
  before physically deleting v1 Build/Select IDL. Runtime service retirement is
  complete; historical source/IDL deletion is not. Exact paths are in the
  retirement report, not hidden as production traffic.
- Full physical penetration/coverage assessment and real-cell acceptance remain
  separate; no real arm movement was performed. The hardware launch was checked
  without starting hardware or publishing actuator commands.
- G remains frozen; Livox-only/mixed, Atlas efficacy and depth/height policy
  tuning remain deferred by user scope.
