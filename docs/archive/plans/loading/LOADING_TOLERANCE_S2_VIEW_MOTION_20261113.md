# S2 private-scene native camera-view motion preparation

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-MOTION
- base_revision: 72e94988e4f74f278728e7743313ed4361983450
- depends_on: S2-VIEW-PROPOSALS

## Requirement and boundary

Turn a source-bound camera hypothesis into a plan-only timed joint path through
existing private-scene MoveIt IK, connection and independent native trajectory
certification. Use the exact captured robot model to derive the fixed
suction_contact_frame-from-optical transform; reject unknown/nonrigid/mismatched
camera chains. Do not use guessed camera/tool offsets, old global observation
planning or a camera point as a robot motion permission.

The view scene is a full private copy of the caller's admitted O/static snapshot,
including occupied/unknown and full ULD geometry. Preserve unrelated objects,
meshes, ACM, padding and robot state. Insert/verify the measured stationary pickup
box and disallow ALL robot-box contact while observing; no suction exemption.
Existing attachments reject. Do not erase O cells to make the view possible.
Caller static-world admission and live source-current callbacks remain mandatory;
check before work and after certification, including model/hull/O content/source
lifecycle. The returned route binds both original snapshot identity and derived
view scene, exact source acquisition/domain/camera target/start joints.

Caller supplies explicit IK seeds/count, velocity/acceleration scales, positive
sample cap and deadline. Keep geometric corners when timing. Check endpoint FK,
controller-interpolated samples and native certificate identities; partial/refused
work never returns a motion plan. This does not execute or authorize movement,
retain a grasp, fuse observations or decide production observation defaults.
Owner integration must still validate latest source/start state at dispatch,
consume a terminal controller result and then uniquely associate/reprepare.

## Acceptance

One deterministic AND per constructed case, no rate/production-SLA claim.
Required pure tests: two different wrist states derive the same nonzero camera
mount; missing/extra-moving camera frames refuse; observed source/target/model
mismatch refuses; original snapshot unchanged; unrelated O/ULD-like world
objects/meshes/ACM/padding survive; measured box is present with no touch exemption;
conflicting ID, attachment, invalid seeds/time/sample cap and cancellation refuse.
Certification identity/elapsed/sample/limit failures refuse without a plan.

Actual native generated-interface tests use existing KDL endpoint, OMPL connector
and ValidateRouteV2 executables on isolated domain175 with a six-axis fixture
extended by an explicit fixed optical frame. At least one complete view path
must certify with exact camera FK and timed samples; same target with a blocking
world object must refuse; unreachable target, blocked starting state and source
revocation after actual native work must return no plan. An untriggered required
case is not_evaluated, not pass. Existing scenes, IK, connection, certification and
whole-preparation tests must remain passing. These synthetic native tests do not
certify full S20/O execution; that remains a later mandatory integration case.

## Commands / source freeze

Before each numbered run archive exact source and dirty-state hashes, native
executables/model/config and recorded argv/env. Unit command:
`scripts/production/run.sh python3 scripts/production/test_source.py -q
src/luggage_planning/test/test_pickup_view_motion.py
src/luggage_planning/test/test_joint_operation_scenes.py
src/luggage_planning/test/test_joint_operation_ik.py`
plus relevant timing/connection/certification modules discovered before preflight.
Native command replaces the selection with new test_pickup_view_motion_native.py
and existing native preparation/endpoint modules as independent fresh runs.
Native executable paths are absolute install-production/luggage_planning/lib/
luggage_planning/{grasp_local_check_node,snapshot_joint_path_node,validate_route_node}.
Freeze final exact selections before invocation. Source drift invalidates run.
After exact-owned commit, production/build.sh with fresh evidence must pass with
changed_inputs=[] and installed byte/import checks must pass. No Gazebo in this
unit and no parallel simulator is launched.

## Evidence dump matrix

Root docs/status/evidence/loading_tolerance_go/20261113/s2_view_motion_*.

| Boundary | T1 | Trigger | T2 data | Window/budget | Inspection |
|---|---|---|---|---|---|
| camera/model/scene join | source/model IDs, target, reason | refusal/assertion | original+derived scene CDR, domain/view/proposal, camera mount, joints | single deterministic case,64MiB | archived-source selected-node replay |
| IK / connection | request identity/states/reason/timing | any incomplete/failed result | exact private scene and native request/response CDR, logs | one actual query pair,64MiB | existing native services with archived model |
| timed certification | trajectory/certificate identity, sample counts | any failed check | timed knots, native samples/scenes/request/response, contact results | one route,64MiB | ValidateRouteV2 replay |

512MiB suite cap; fresh folders, no overwrites. Keep original failures, trigger
inputs and teardown receipts before repair/retry. All artifacts hash exactly,
workers terminal/native exits0 and required boundary records present. Capture
failure makes evidence incomplete. Capture overhead stays in observed times;
no production timing threshold is inferred. Retain failures through final audit.
