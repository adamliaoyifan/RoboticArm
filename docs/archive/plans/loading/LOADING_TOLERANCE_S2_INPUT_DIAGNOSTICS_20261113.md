# S2 input refusal diagnostics

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-INPUTS
- base_revision: 141aaddbc8d2dc64ce01a88d330fceca4b3eeeab
- scope: subset of S2, independent of pending automatic loaded-recovery decision

## Requirement

Replace the ambiguous initial domain-or-joints unavailable refusal by separately
observable causes, without changing input validity, geometry, acquisition age,
history retention/revocation, planning, movement or observation behavior.
Missing handoff is not proof of deficient camera coverage; do not trigger motion.
Sim run 02's historical cause remains unknown regardless of constructed tests.

## Acceptance

Three constructed actual generated-RPC cases remove domain, joints, or both.
Each is run once (AND over three deterministic conformance units, not a reliability
claim). Require success false, no plan legs/barriers, exact distinct reason,
JSON boundary missing-input list and per-input availability, no scene/backend
search call, and completed RPC with released busy lock. Restore each fixture and
prove a healthy generated RPC reaches PLAN_READY in the same fixture afterward.
No snapshots, vacuum, controller calls or new observation actions are introduced.
Run the existing full native preparation test module to exercise healthy and
revocation paths; all enabled cases must pass, skips counted separately.

## Procedure

Use scripts/production/run.sh with scripts/production/test_source.py and existing
native grasp_local_check_node, snapshot_joint_path_node, validate_route_node under
install-production. Set JOINT_NATIVE_ENDPOINT_EXECUTABLE,
JOINT_NATIVE_CONNECTOR_EXECUTABLE, JOINT_NATIVE_CERTIFIER_EXECUTABLE to their exact
installed paths and JOINT_ENDPOINT_EVIDENCE_DIR to a fresh evidence directory.
ROS domain 175 is isolated by the existing fixture. No Gazebo is started.
Test src/luggage_planning/test/test_joint_operation_preparation_native.py.

## Evidence and revision rule

Archive exact command, base revision, owned diff and unrelated dirty list before
testing under docs/status/evidence/loading_tolerance_go/20261113/s2_input_01.
Keep original generated request/response and domain/joints-availability dump,
failed boundary original CDR and fixture/native logs. Existing fixture archives
scene/model/native commands and teardown; require capture_complete and all native
exit codes zero. Dump per test <=64MiB; suite <=512MiB, no overwrites. An absent
required boundary is incomplete, not pass. Inspect .json/.jsonl metadata and
original CDR using the existing native-fixture decoder. No scored product run;
startup rehearsals may repeat with separate preserved folders. Any source change
during test requires rerun under a fresh directory. Commit only owned paths.

## Pending broader scope

Active views, same-slot candidate recovery, post-seal authority and O/G acceptance
remain in the parent plan / interactive review. This task does not close S2.
