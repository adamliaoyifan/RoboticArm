# Selected G/O whole-operation wiring and ordered initial declaration

Parent LOADING-TOLERANCE-GO-20261113; subtask G-PRODUCTION-WIRING generation1.
Owner eng/codex/gpt-6; base/plan revision b6be17ab83221c26e7de812fb5cf5cbc974e82d0.
Depends on G-EMPTY-INITIALIZATION. O finite job27 remains the existing full-model
witness; this component makes G selectable and does not certify G three boxes.

## Implementation and invariants

1. Shared occupancy_backend=observer|grid_g selects exactly one owner in the
   grouped joint_operation production profile. Existing operation_o_sources knob
   selects the shared RGB-D or RGB-D/LiDAR streams for either backend. Same full
   model/self-mask, acquisition TF, native resolution and configured optical
   bounds. No sensor/fusion/margin/placement changes or semantic geometry injection.
2. G's explicit-empty production mode waits for the authorized declaration before
   accepting any observation transaction. Store lock orders declaration vs writes;
   no sleep, retry race or fabricated frame. Default standalone mode remains
   measured. After reset of an initialized owner, measured rebuilding is allowed;
   declaration is not repeated. Effective configuration records this policy.
3. Focused map session adapter owns backend lifecycle/init commands. Snapshot
   ports expose a cheap pinned reference (geometry/UUID/revision) for request
   issuance without first reading the entire volume. O lease and G token cleanup
   remain mandatory on success/refusal/timeout. Preparation still obtains and
   validates its independent complete map. No token permits stale execution.
4. Driver initialization, readiness, pickup preparation, return-view collision
   map, failure capture and persistent box-loop identity use selected ports.
   G uses lossless UUID and native provenance. Prepare/runtime receive matching
   map_backend and resolution. Placement requires native volume for both.
5. Common source and frame contracts remain; documentation identifies the exact
   production command/configuration. Legacy segmented flow stays explicit only.

## Acceptance: finite deterministic component matrix

Each named unit has one run per source and installed mode; all must pass (100%
per deterministic predicate, no production reliability inference). Missing unit
is not_evaluated, not success. No scored Gazebo budget is consumed here.

- Launch actual resolved parameters at observer/grid_g x rgbd/rgbd_lidar x
  .01/.02m: exactly one owner, correct selected topics, same effective resolution
  on owner/placement/prepare/runtime, native volume admission, matching URDF/SRDF,
  explicit-empty ordering only for composed G. Invalid backend refuses before
  artifact/node effects. Defaults resolve from declared launch arguments.
- Real Store before declaration: semantic and physical observation transactions
  refuse without state/time/dedup changes. Declaration unlocks first real hit;
  concurrent serialization cannot integrate before initialization. Reset revokes
  declaration but admits genuine new measured rebuilding. Immediate mode unchanged.
- Actual generated O and G lifecycle/initializer/query messages: selected service
  only, declaration fields match authority/epoch/geometry/config; backend/epoch/
  configuration/source failures never silently choose another owner. G identity
  remains UUID. Pinned reference issues no dense/surface pages; ordinary refusal
  and late reply release native resources. Prior frozen reference remains unchanged.
- Actual pickup request uses selected reference, no slots/GT substituted. Driver
  --start controls initialization/motion; ready-only does not initialize. Return
  view uses full actual map and preserves obstacles until terminal motion.
- Existing map source/empty/physical tests, launch/driver/cycle/pickup recovery
  tests and native map snapshot port tests pass with zero failures/errors/skips.
- Actual G node on isolated ROS domain: configured wait mode refuses early cloud,
  generated initializer succeeds, subsequent measured cloud integrates; reset then
  measured rebuild succeeds. Preserve CDR and state output, stop all owned nodes.

Freeze exact test list in evidence/run_tests.py before first run. Commands:
scripts/production/run.sh /usr/bin/python3
docs/status/evidence/loading_tolerance_go/20261114/g_production_wiring/run_tests.py
source source01; scripts/production/build.sh --evidence
docs/status/evidence/loading_tolerance_go/20261114/build78; runner installed
installed01. Repairs use fresh attempt/build names. Source/installation owned
bytes must match; all build inputs stable. Preserve concurrent foreign changes.

## Evidence and dump matrix

Root docs/status/evidence/loading_tolerance_go/20261114/g_production_wiring/.
T0 revision/dirty state, selected input matrix, exact commands/environment,
exit/timing/JUnit, build/install hashes and process teardown. T1 test identities,
resolved launch manifests and request/result stages. Failure trigger = any
assertion, exception or timeout. T2 = exact analytical fixture/runtime source,
generated request/response CDR for RPC boundaries, before/after Store state and
full traceback. Window one transaction/lease and its upstream fixture, not a
continuous whole-module dump. Replay via runner with a fresh attempt name.
Per attempt128MiB, total2GiB; archive/compress source and retain failed attempts.
Missing inputs or lost receipts make evidence incomplete. Capture overhead is
included in component timing; no speedup claim. No Gazebo/controller starts in
this component; later full-model rehearsal must follow simulation exclusivity.

Next components: selected full-model startup rehearsal; then frozen G
floor/floor/stack witness with observed release feeding the next box, qualified
Atlas/full static world, physical contact and separate enclosure verdicts;
continuous paging/mixed-input measures and remaining parent requirements.
