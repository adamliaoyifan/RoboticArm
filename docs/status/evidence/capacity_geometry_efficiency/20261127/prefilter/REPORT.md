# Bound payload target prefilter

Implementation `f40d2e1ef8f45c4867f8a04054a564574bb6f663`, O2 of
`docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md`.

## Results

- Focused behavior tests: **51 passed** (`pytest04.log`).
- Replayed128 independently captured native local requests, checking request and
  response CDR hashes plus request/snapshot/model joins.
- Archived terminal release collisions: **107/107 rejected**, all with a release
  witness after accounting for native accepted TCP residuals.
- Independently native-valid controls: **19 controls, zero false rejections**.
- Single replay prefilter timings: total4.708s, median29.405ms, P95 51.146ms.
  These are diagnostic wall timings, not a paired performance or capacity claim.
- Zero new native RPCs, Gazebo starts, scored units or margin changes.

The107 terminal cases include release Atlas reachable86/marginal8/unreachable13;
entry reachable88/unreachable14/unknown5. These labels are reported from the
independent historical Atlas analysis and are not prefilter inputs or vetoes.
The2 remaining native-negative seed1 local requests also produce target
collision witnesses. They are recorded separately from the107 predeclared
terminal controls; this does not reclassify seed1 connection timeouts.

## Behavior and scope

The proof consumes the actual local request: conservative dimensions, complete
box-to-TCP transform, current release/entry poses, full world objects and ACM.
Both CollisionObject.pose and primitive_poses participate. A proof-only inner
box accounts for existing native TCP residual acceptance (0.1mm and0.001rad),
including eccentric attachment radius. Actual safety geometry stays unchanged.
Only strict overlap of this inner box with an allowed-to-collide=false world
BOX can veto this binding. Exact touching and tolerable tiny overlaps defer.

Unknown frames, non-BOX geometry, invalid inputs, conflicting defaults and
asymmetric/malformed ACM permissions defer. The checker does not claim whole
scene clearance, physical collision, global unreachability, bin-full or another
grasp's failure. No result cache exists; same labels with changed scene/target/
dimensions/ACM are checked again. Native DEADLINE is not cached.

`NativeOperationEndpointPort.solve` and `solve_place` retain the guard for direct
callers. The public `prefilter` hook lets preparation reject a materialized
candidate before Atlas augmentation, native quota charging and candidate yield.
The root integration owner adds that generator hook and its accounting test.
Accepted candidates may be checked again in solve; there is no mutable cached
query. Rejections preserve exact request CDR separately as `prefilter_request`
with a SHA-bound diagnostic and `native_submitted=false`; they are not RPCs.

## Reproduction

Run from workspace root:

```bash
source /opt/ros/humble/setup.bash
source /tmp/elfin-compact-capacity-20261126/install-production/local_setup.bash
export PYTHONPATH="$PWD/src/luggage_planning:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 -m pytest -q src/luggage_planning/test/test_joint_operation_target_geometry_prefilter.py src/luggage_planning/test/test_joint_operation_endpoints.py
python3 docs/status/evidence/capacity_geometry_efficiency/20261127/prefilter/replay_archived.py
```

`pytest01.log` preserves the initial collection failure: ROS launch_testing's
autoload plugin scanned unrelated fixtures and imported missing
`pickup_continuation_fixtures`. Disabling plugin autoload is the explicit focused
test environment; no product change masks that harness issue. `pytest02.log`
contains49 passing tests before the public hook, `pytest03.log`/`pytest04.log`
contain51 passes after it. No product failure was discarded.

`archive_replay.json` preserves all128 verdicts and exact historical input/output
paths/hashes. Those immutable CDRs remain in the retained G7 baseline; no duplicate
payload copy is created. `manifest.json` binds current source hashes, environment
and artifact inventory. The historical replay ran before commit; its exact core
module bytes match this implementation. Whole-chain/live capacity remains outside
this unit's demonstrated coverage.
