# 2026-11-11 -- joint-operation-assembly

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-3-ASSEMBLY
- depends_on: ST-3-NATIVE-CONNECT,ST-2-PAIRS
- revision: e1d5b45b
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 12:12 -- codex/gpt-6

Implement complete-operation assembly and private three-phase scene/certification ports toward PrepareJointOperationV2. Preserve full directed endpoints and exact branch/winding, distinguish release box from settled target with existing 0.05m release policy, compose conservative payload only through frozen geometry, retain ungrasped world box/predicted attachment/released-world box by phase, connect actual start and pick lift to place entry, time original knots and require controller-sampled whole-chain native validation before PLAN_READY. Deterministic behavioral matrix: alternate pick branch recovers failed connection, release obstacle blocks retreat, bad/missing certificate and stale scene refuse, no motion side effects or partial PLAN_READY on deadline. Every positive deterministic fixture must complete, every named negative must reject; ROS generated bindings round-trip and isolated build must pass; preserve source/inputs/outputs/logs for failures. Native and production adoption evidence required before closing entire ST-3; bounded prerequisites may be separately committed without closing this thread.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`

## Open

- Implement complete-operation assembly and private three-phase scene/certification ports toward PrepareJointOperationV2. Preserve full directed endpoints and exact branch/winding, distinguish release box from settled target with existing 0.05m release policy, compose conservative payload only through frozen geometry, retain ungrasped world box/predicted attachment/released-world box by phase, connect actual start and pick lift to place entry, time original knots and require controller-sampled whole-chain native validation before PLAN_READY. Deterministic behavioral matrix: alternate pick branch recovers failed connection, release obstacle blocks retreat, bad/missing certificate and stale scene refuse, no motion side effects or partial PLAN_READY on deadline. Every positive deterministic fixture must complete, every named negative must reject; ROS generated bindings round-trip and isolated build must pass; preserve source/inputs/outputs/logs for failures. Native and production adoption evidence required before closing entire ST-3; bounded prerequisites may be separately committed without closing this thread.

## Claim -- eng/codex -- 2026-11-11 12:13 -- codex/gpt-6

- started_at: 2026-11-11T12:13:18+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-3-NATIVE-CONNECT=1,ST-2-PAIRS=1


## Progress -- eng/codex -- 2026-11-11 12:44 -- codex/gpt-6

Assembly/private scenes/native certification prerequisite gate: 170 passed,
zero skipped at `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/run_07/`.
Real MoveIt connector plus whole-chain validator exercised together; local IK
endpoint branches remain explicit precomputed fixtures in that case. Released
retreat collision and frozen attachment invariants are behaviorally exercised.
This thread remains claimed/open: endpoint/provider/service adoption is not
complete. No deploy_update artifact was qualified and no controller was started.
Role note: `docs/agents/eng/2026-11-11_1244_joint-operation-assembly.md`.

Prerequisite commit: `e5d44afc`. Thread remains open under the existing claim.

## Progress -- eng/codex -- 2026-11-11 13:03 -- codex/gpt-6

Native endpoint adapter/seed-hint prerequisite: 193 passed, zero skipped at
`docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/endpoints_04/`.
Complete native case now uses real KDL endpoint branches, real OMPL alignment
and carrying connections, and native controller-sampled whole-chain checking.
Failure before fix preserved native request/response and exact joins near 1e-22;
producer now keeps the original IK endpoint. No threshold was weakened.
Root measured candidate/provider/preparation callback and production execution
remain open. Role note `docs/agents/eng/2026-11-11_1303_joint-operation-endpoints.md`.

Native endpoint prerequisite commit: `d5a47752`. Existing broad claim remains open.

## Clarification -- eng/codex -- 2026-11-11 14:13 -- codex/gpt-6

User approved preserving the measured suction attitude and expanding the conservative
payload when the yaw-only box Z and fitted contact normal disagree. Do not flatten
either input or change existing surface-quality/whole-footprint/collision gates.
For nonparallel axes, use the existing configured height-growth allowance on both
local-Z sides and existing away-position allowance on both tool-Z sides: neither
face direction is assumed. Compute exact continuous tool-yaw extrema of all expanded
corners. Parallel inputs retain existing one-sided construction and digests.
This is an uncertainty enclosure, not contact permission. The envelope orientation
may be tilted in world; consumers must use its full pose and cannot treat WDH as
a world-aligned AABB.

Prerequisite acceptance: deterministic geometry matrix over small/large tilt,
eccentric translation, directed orientation, yaw half-ranges 0/5/100/180 degrees,
size/position uncertainty and both box-Z hemispheres must contain every independently
computed corner sample (361 angles per case). Every case must pass, rather than
using a statistical success-rate gate. Parallel fixtures/digests must match the
pre-change implementation; frozen nominal inputs and full-pose round trips must
remain unchanged. Native phase-scene serialization must preserve transformed
geometry; focused planning/geometry regressions must pass. Save the original
unsupported-tilt failure and inputs before mutation. This does not qualify an atlas
or complete production candidate/service adoption.

## Progress -- eng/codex -- 2026-11-11 14:18 -- codex/gpt-6

Approved tilted-contact enclosure prerequisite: 125 tests passed, zero skipped.
24 deterministic tilted geometry cases cover 554496 independent corner/error/yaw
samples; 12 parallel pre-change digests remain identical. Actual generated-message
CDR and three-phase/local-endpoint inputs preserve full envelope orientation;
flattened released-world geometry is rejected. Original unsupported-tilt input
and failure, source snapshots, log/JUnit and matrix are durable under
`docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/tilted_envelope_01/`.
No physical tilt allowance or quality threshold changed. No tilted native
collision or deployment success-rate claim. Root provider/preparation and execution
adoption remain open. Role note: `docs/agents/eng/2026-11-11_1418_tilted-attachment-envelope.md`.

Tilted enclosure prerequisite commit: `33a4e4fb`; existing claim stays open.

## Progress -- eng/codex -- 2026-11-11 14:22 -- codex/gpt-6

Next prerequisite consumes the actual directed-quality service: pin independently
provided observed domain/detection/model, exact requested UV/yaw and acquisition,
verify each returned pose/quality evidence digest and whole physical footprint,
then derive one measured box-from-contact transform and normal-aligned pick
references. No re-yawing of accepted legacy points. Preserve complete-batch
negative verdicts; invalid, timeout or cancelled batches return no contacts.
One late in-flight native request must prevent a second submission.

Acceptance: generated CDR service-to-consumer positive and all-negative cases;
reject changed identity/query/order/pose/metrics/evidence and missing physical
support even when a receipt is rehashed. Test all four directed yaws and exact
subcell offsets, retain tilted normals, and compose the same G through four
box target orientations. Every named deterministic fixture must pass with
no tolerated failure; no deployment reliability inference. Native ROS service
consumer transport must terminate all nodes/executors and preserve request/response
CDR. Existing perception and planning behavioral suites must remain green.

## Progress -- eng/codex -- 2026-11-11 14:31 -- codex/gpt-6

Directed quality now has a real planning-side service consumer. Final gate:
288 passed, one redundant older native fixture skipped; the new native client
transport passed and teardown is terminal. It validates query/acquisition/domain/
policy/sample/receipt and full support, preserves actual fitted pose, derives
shared G and normal-aligned pick references. Late requests retain the backend
slot; invalid batches yield no partial contacts. Evidence and exact failure
fixture are under `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/contact_consumer_04/`
and `contact_consumer_03/matrix_failure/`. Role note
`docs/agents/eng/2026-11-11_1431_joint-operation-contact-consumer.md`.
Production candidate/root preparation and execution adoption remain unfinished;
no claim of full ST-1/3 completion, qualified atlas or deployment performance.

Directed contact consumer prerequisite commit: `6df7df34`; existing claims remain open.

## Progress -- eng/codex -- 2026-11-11 14:38 -- codex/gpt-6

Continue production candidate construction under the existing claim. A target
box pose and a current/atlas tool-pose hint back-project into measured pick
plane UV/direction. Bounded geometric centre proposals require complete observed
physical footprint and do not issue quality permission. Actual quality service
results then determine one G, frozen geometry, release/settled poses, existing
normal-aligned pick clearances and existing container-axis place approach/exit.
Only the explicitly associated measured pickup object can be replaced privately;
a conflicting existing object's geometry must refuse. Preserve caller's exact
box centre/orientation and existing release policy, with no inferred support.

Acceptance: real quality producer->consumer->candidate->native endpoint request
CDR retains both nominal targets and shared G, full tilted envelope pose, all
other obstacles and original snapshot bytes. Cover 4 target yaws, eccentric
preferred contact, margin-boundary clipping, interior hole/capped search, quarter-
turn footprint, rejected quality, opposite tool direction, conflicting pickup
identity and complete private phases. Every named deterministic fixture must
pass; no deployment success-rate interpretation. Source/inputs/outputs/logs and
any failure must be durable before retry. Root service and actual native whole-
chain adoption still required before this broad task closes.

## Progress -- eng/codex -- 2026-11-11 15:02 -- codex/gpt-6

Target-side hint -> observed eccentric query -> real quality -> exact G/frozen
payload/private operation candidate -> actual endpoint-request CDR join verified.
251 passed, two optional tests skipped; all 23 new candidate cases passed.
Evidence `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-3-ASSEMBLY/candidates_03/`.
Earlier runner wiring failure ran zero units and is preserved under candidates_02.
Existing clearance behavior retained; conflicting pickup identity refuses and
all other obstacles/source scene bytes survive. Geometric proposals never confer
quality or motion permission. Caller still owns actual OCC/hull/stacking admission.
Root service/input collection, atlas refinement and execution adoption remain
open; no native/deployment improvement claim. Role note:
`docs/agents/eng/2026-11-11_1502_joint-operation-candidates.md`.

Candidate-construction prerequisite commit: `e3fb270a`; broad claim remains open.

Next root integration pointers (discovery already performed, do not restart):
`place_prior_node.py` lines 160-205 show owner require_confirmed_map query,
GetPlanningScene components, exact GetCargoVolumeV2 epoch/content-digest request
and build_private_snapshot. Reuse ConfirmedSurfaceStore/immutable top-domain
subscription, actual model bytes/hash and current canonical measured joints.
A root read-only prepare service must share one absolute deadline across these
reads, quality, endpoint/OMPL and certifier, and recheck source map/domain/world
before returning PLAN_READY. JointOperationPlanner currently accepts duration
only; add optional absolute deadline rather than resetting budget after reads.
Pin volume response epoch/digest too, not only service request. Existing
`enumerate_placements` generates measured support/hull candidates; caller slots
must retain exact centre/directed orientation and pass bounded same-snapshot
admission, never be silently snapped. `BOX_OBJECT_ID` is pickup_box in
planning_scene_client; candidate factory now protects existing association.
`load_suction_contact_model` is in luggage_description.suction_contact_model,
not perception. `trajectory_timing.cartesian_joint_limits` gives the actual
scaled hardware-capped limits for certifier; do not invent a second policy.
Current default place gap .05m, entry clearance .15m and exit extra .10m;
pre-grasp .30m, approach .25m, lift .35m. Native full-pose fixture is
`test_joint_operation_endpoints_native.py::candidate_for` with real down-facing
tool at q=(0,-.6,1.2,0,-.6,pi), alternate place q=(0,-.4,1,0,-.6,pi).
Use actual root callback and generated service in integration, not another
standalone helper as completion. Verify deep/fallback fairness under the same
global 3-attempt budget: current planner iterates all branch pairs in one
candidate before advancing, so a locally viable but unconnectable deep candidate
can consume all attempts. Reproduce before adjusting ordering/resource policy.
Qualified atlas/deploy scene still absent; report no prior and use online IK.

## Progress -- eng/codex -- 2026-11-11 15:08 -- codex/gpt-6

Reproduced deep-candidate starvation before change under the original global
three-branch budget: one deep candidate consumes all three, valid fallback never
reaches endpoint evaluation. Exact fixture/requests/trace preserved under
`preparation_01/baseline_branch_starvation.json`. Add an explicit optional
per-candidate branch cap (root profile two, global three retained) and one absolute
end-to-end deadline. Legacy planner default branch policy stays compatible.

Implement actual independent PrepareJointOperationV2 root callback/node: admitted
confirmed surface + exact volume epoch/content digest + full private MoveIt scene
+ matching observed domain + measured current joints/model; generate exact
OCC-admitted slots and real directed contacts, call existing native ports, then
revalidate source world/map/domain before emitting a certified plan. No scene,
controller, vacuum or OCC mutation ports. Missing atlas remains explicit online
fallback. Behavioral gate: positive complete generated response, all mismatched
inputs and late/stale results produce inactive plans; exact target preservation,
whole deadline, backend busy, deep-to-fallback and native whole-chain integration.
All deterministic named cases must pass, every live fixture must terminate,
request/response CDR and source/failure artifacts durable. Production execution
adoption remains a separate required part of this still-open broad task.

## Progress -- eng/codex -- 2026-11-11 15:38 -- codex/gpt-6

Actual independent prepare entry now exercised through generated ROS service,
real quality, native local IK, OMPL connections and full timed-chain collision
certification. `preparation_native_05/`: 211 passed, one older optional transport
fixture skipped; all 15 new API units pass. Final scene-read race tests reject
changed world/domain/OCC/current q; busy, shared deadline and capture failure also
return inactive plans. Three native processes exited zero, root worker joined.
CMake install and installed launch argument inspection passed. No execution port,
Gazebo, deployment qualification, latency or capacity claim.

Broad task remains claimed/open. Root currently uses online IK without qualified
atlas. Automatic pool is bounded solver-first/shallow plus directed half turns;
not complete four-orientation/continuous requested-pose search. Need extend this
without mislabelling a pool miss as unreachable, integrate atlas hints under actual
identity, and wire production execution barriers. Deployment freeze/resampling
still waits for the separately authorized cleanup. Detailed role note:
`docs/agents/eng/2026-11-11_1538_joint-operation-prepare-entry.md`.

Prepare entry committed at `51c2a5e0`; role/evidence pointers above. Owned files
clean after commit; shared unrelated asset cleanup is retained.

## Progress -- eng/codex -- 2026-11-11 15:44 -- codex/gpt-6

Continue actual atlas-to-native integration under this assembly claim. Add a
read-only exact-target IK boundary using the same native world-rooted model and
private carrying scene. Bind original scene CDR SHA/model/request/snapshot; seeds
are proposals, all returned q require native bounds/FK/full collision checks.
Consume contact and true stored transit targets independently, online-connect
valid pairs, retain branch provenance as endpoint hints, and preserve bounded
online fallback. Qualification requires explicit byte-bound reviewed artifact
and matching runtime model/scene/hull identity; no historical deployment data is
promoted. Acceptance: real native pair with distinct stored transit target reaches
both refinement and connection and then a complete certified operation; reject
stale identity, invalid seed/bounds, changed payload/obstacle and expired deadline
with no partial success. All named deterministic units must pass once; no
statistical or deployment performance claim. Preserve CDR, model/config/seed
source, logs and failed boundary; 256 MiB process capture bound, fresh directories.

## Progress -- eng/codex -- 2026-11-11 16:07 -- codex/gpt-6

Actual qualified atlas to native carrying IK/pair connection to whole-chain prepare passed 81 deterministic units, with 15 existing native prepare regressions separately passing. See docs/agents/eng/2026-11-11_1607_joint-operation-atlas-native.md. Synthetic fixture only; deployment qualification and execution remain open. User confirms cleanup finished: audit current source/install/model then freeze and resample.


## Progress -- eng/codex -- 2026-11-11 19:40 -- codex/gpt-6

Actual motion owner is committed/tested at a9a33418. Final source audit identifies two unclosed execution premises: preparation currently reads G unconditionally although placement defaults to O; actual vacuum uses live TCP plus frozen box observation whereas strict provider requires same-stamp poses. Questions are pending with the user. Preserved exact-source findings under ST-4-INTEGRATION/source_audit_01; final integration is not dispatch-ready until decisions are frozen. Full0-4 objective remains unchanged and uncompleted. Prior G-native/component passes do not establish O/default deployment or full execution adoption.

## Progress -- eng/codex -- 2026-11-11 20:29 -- codex/gpt-6

User default-O checkpoint implemented at 2cbe1397bf5ea806b0d59839bcd93d4792bf611a. Actual O observer + frozen acquisition owner + real prepare root and three native MoveIt ports produce a complete six-leg certified plan with no G services/publications. Nine O source cases,33 G compatibility cases and99 offline gates passed; source identity/epoch/config, latest lease, stale acquisition/reset/unknown-volume and late-source changes checked. Evidence ST-3-O-SOURCE/summary.json; role note 2026-11-11_2028_joint-operation-observer-source.md. This does not close complete-operation execution, stationary actual attachment or observed post-release adoption.
