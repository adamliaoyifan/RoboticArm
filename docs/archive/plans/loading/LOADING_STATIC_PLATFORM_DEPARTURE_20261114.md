# Static workspace coverage and bounded pickup departure

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S3-STATIC-DEPARTURE
- owner: eng/codex/gpt-6
- base_revision: ac45f3b73a858d2ca534e21bda43edba3dd03275
- plan_revision: ac45f3b73a858d2ca534e21bda43edba3dd03275
- generation: 1
- depends_on: S3-CONNECTION-REPAIR
- dispatch_ready: yes

## Requirement and scope

Job23 completed floor/floor/stack functionally but recorded loaded box2 touching
pickup_platform. The scene omitted this configured obstacle. Native replay adds
only the platform and detects the carry collision; the same replay detects an
initial conservative-envelope/table overlap while the nominal box is above it.
Repair both representation and initial support handling before another scored
simulation. A change that merely rejects every pickup is not acceptance.

Shared static box specifications own configured pedestal/platform world poses
and dimensions. Platform configuration describes its bottom, requiring a rotated
local half-height composition for collision centre. Scene synchronization,
preparation, execution scene admission and simulation readiness use this same
source. ULD mesh admission stays exact. No ground-truth planning input, sensor
algorithm change, envelope shrink, guessed physical error or global ACM bypass.

## Pickup departure contract

Extend existing CheckGraspLocalPaths and RouteLegV2 with one optional typed
pickup-departure descriptor; no new service generation. Empty disables it.
Descriptor contains support object id, nominal dimensions, tool-from-nominal-box,
world-from-start-tool and world-from-finish-tool. All transforms are explicit.
The bound scene supplies the actual support BOX and attached conservative BOX.
Missing, ambiguous, malformed or mismatched bindings refuse before permission.

Native local checks and independent controller-sampled final certification must
both enforce the following; execution rebuilds the descriptor with active actual
attachment rather than reusing a stale predicted permission:

1. Exactly one world support BOX; shape pose composes object and primitive pose.
   The nominal vertices are inside its top footprint and do not penetrate its
   top plane while initial envelope/support overlap is permitted.
2. Fixed nominal/tool and conservative/tool transforms; conservative box contains
   nominal box. No fixed overlap allowance. The nominal/conservative projection
   at each actual sampled state determines the possible envelope overlap.
3. Reference lift preserves tool orientation and moves along measured outward
   tool normal; its component along support normal is positive. Target must
   clear the complete conservative envelope. Numeric geometry tolerance is
   1e-7m; this is arithmetic comparison tolerance, not physical clearance.
4. Actual path must not lower nominal support clearance below its starting
   value. Before full envelope departure its nominal footprint remains inside
   support. After full conservative clearance, re-entry is forbidden.
5. Only owned payload/support contacts during pick departure can be reported
   separately. Arm/panel/other-object contacts remain forbidden. Carry and
   release/retreat retain strict collision checking with platform present.
   No automatic loaded reroute or attachment/contact change.

Local IK trial callbacks are stateless; the complete returned departure path is
then checked in order. Failed random IK trials must not consume departure state.
Final timed certification independently checks ordered controller samples.
Higher-level response admission accepts scoped support contacts only when the
descriptor/pair/phase bindings match; legacy whole-operation fixtures remain
strict when no descriptor is enabled.

## Implementation and acceptance

One owner implements through qualification, with no handoff for routine tests.
All component cases run once per source and installed tree; every listed case
must pass, zero skipped/error/failure. This is deterministic contract coverage,
not an estimate of stochastic per-operation reliability. Native complete-path
positive is a finite existence witness, also not a reliability claim.

| Boundary | Workload and expected observations |
|---|---|
| Static specs/sync | Enabled/disabled pedestal and platform; nonzero xyz/rpy; local bottom-to-centre transform matches analytical rotation within 1e-9m; invalid shape/pose fails before scene mutation; platform added exactly once, unrelated objects retained; no new platform ACM permission. |
| Admission/readiness | Correct object and MoveIt-normalized pose pass; missing, duplicate, wrong size/pose/frame/primitive fail; disabled objects not required; runtime refuses missing geometry before issuing scene effects; readiness waits until all configured objects exist. |
| Departure geometry | Positive nominal support with derived conservative overlap passes; penetration, unsupported footprint, inward/downward departure, stale attachment, wrong/duplicate support, invalid reference and incomplete final clearance refuse. Same support collision after departure refuses. Another obstacle and robot/platform collision refuse. |
| Native replay | Preserve job23 old wire before rebuilding. Exact old carry with configured platform remains invalid at its recorded payload/platform collision. Old scene fails new static admission. Keep raw inputs and responses. |
| Native positive | At least one new full-arm local pickup departure AND newly connected/timed complete six-leg route pass the same configured platform plus original ULD/O/payload. Local RPC <=10s, connector <=45s per request, native validator <=30s; complete diagnostic <=600s. Missing positive is not_evaluated, never pass. |
| Existing regression | Preserve all 22 prior groups/1277 checks, plus new static/departure cases; zero errors/failures/skips in source and installed. Generated interfaces and binaries rebuilt together; installed/source byte parity passes. |

Commands, in order from workspace root:

1. `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_static_departure/export_job23.py` preserves portable old-schema fixtures before any interface build.
2. `scripts/production/run.sh /usr/bin/python3 scripts/production/test_source.py src/luggage_planning/test/test_static_workspace.py src/luggage_planning/test/test_joint_operation_scene_admission.py src/luggage_planning/test/test_static_scene_sync_concurrency.py src/luggage_gazebo/test/test_operation_readiness.py -q` checks static behavior.
3. `scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build67` rebuilds all production packages; use a new numbered receipt if already occupied, never overwrite.
4. Extend the prior `s3_connection_repair/gate.py` into `s3_static_departure/gate.py`, retaining every previous group and adding static/departure/native groups. Run via production environment in source and installed modes, separate fresh output folders; each native child uses dedicated domain175 and joins before next group.
5. `scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_static_departure/native.py --evidence <fresh>` runs the frozen matrix and complete positive on domain176 without Gazebo or actuator.
6. `git diff --check`, installed parity/audit; commit only owned files. Record exact tested source hashes, dirty baseline, generated-wire/model/config hashes, commands and scope verdict.

Do not score Gazebo during this component task. After qualification and owned
commit, dispatch S3-O-REGRESSION generation3 with existing whole-model physical
gates; generation2 remains incomplete and its failure evidence is preserved.

## Evidence capture

Root `docs/status/evidence/loading_tolerance_go/20261114/s3_static_departure/`.
Retain <=2GiB component data, gzip raw service payloads; never overwrite earlier
failures. No continuous sensor dump for non-actuating native tests. T0 includes
revision/dirty/source hashes, profile, input matrix, timings, counts, capture
health and teardown. Missing required samples produce not_evaluated.

| Boundary | T1 | Failure trigger | T2 | Window/format/budget | Inspection |
|---|---|---|---|---|---|
| Config to static scene | Object id, pose, dimensions, result | Wrong/missing object | Exact config, typed scene, observed calls | One case, JSON/CDR, <=16MiB | Focused pytest and case manifest |
| Local endpoints | Request/model/scene/attachment ids and elapsed | Refusal/timeout/binding error | Full scene/targets/geometry, raw request/response, contacts/log | One RPC, gzip CDR, <=128MiB | Native fixture and preserved runner |
| Timed certificate | Leg, sample counts, first invalid index | Collision/contract/timeout | Full knots/samples/scenes/descriptors, native response/model | One request plus output, gzip CDR, <=256MiB | Native fixture and manifest |
| Qualification | Test counts, source/install bytes | Any failure or missing sample | JUnit/logs, exact harness and source manifest | One group, <=64MiB | Gate manifests |

All native processes must exit/join and capture_complete/replay_possible be
true before scope pass. Debug timings include capture overhead and are not
production latency claims. Preserve foreign dirty files and do not stage them.
