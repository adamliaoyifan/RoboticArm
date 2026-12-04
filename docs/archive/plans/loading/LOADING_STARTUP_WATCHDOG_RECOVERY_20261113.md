# Bounded controller-probe recovery and pre-operation startup admission

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: STARTUP-WATCHDOG-RECOVERY
- owner: eng/codex/gpt-6
- base_revision: d6e2a276e6268a295bd033a9ab80af039518ac53
- generation: 1

## Evidence and scope

Frozen G3 regression10 first prepare was interrupted: one watchdog RPC timed out
45s while another client captured8manager replies and active controllers.
OnProcessExit then shut down launch. Lower transport cause is unestablished.
Reproduce this boundary with actual ROS services before changing product behavior.
Never disable the watchdog, accept graph names as readiness, extend its45s total,
change sensing/placement/margins/search or rerun the failed scored artifact.

One persistent node/client/executor may issue additional read-only probes within
the same total discovery/response deadline at an explicit positive retry interval
(initial default1s, a scheduling parameter, not a sensor or reliability bound).
Keep earlier pending futures eligible: a delayed first response can still qualify.
Every additional request and actual response has a unique capture label. Bound
the number by the total budget/interval, remove all pending futures at teardown.
No duplicate control actions; this operation is a read-only ListControllers query.

Runner must not dispatch the scored driver until its owned startup watchdog has
an affirmative, byte-verifiable response receipt AND existing independent active
controller/scene/sensor readiness passed. Receipt failure/expiry/launch termination
returns a startup refusal and calls no operation callback. Keep one caller-owned
180s startup deadline across configuration, readiness and receipt admission;
post-start operation budgets unchanged. Fresh evidence folder prevents old receipt
reuse; receipt is local runner-owned diagnostic/control evidence, not perception.

## Frozen finite acceptance

ROS Humble native generated ListControllers, domains177/178, no Gazebo/controller
motion, one triggered execution per constructed mechanism. Baseline exact d6e2a276
watchdog file archived/hash-pinned separately from current source. AND conformance
of finite fixtures, not a production per-box success estimate. Missing triggered
samples produce not_evaluated; actual DDS loss frequency remains unmeasured.

1. Baseline actual service: first probe callback held until test teardown while
   independent later read-only client succeeds. Baseline must return response
   timeout at2.2s; confirms simulated boundary reproduces the production mechanism,
   not its unknown transport cause. No source change until this evidence exists.
2. Current same fixture after fix: independent response and retry response, success
   before the same2.2s deadline; capture all requests/responses. A delayed original
   response arriving after a retry must still be accepted. A later retry response
   must not falsely qualify if none actually arrived. Every blocked fixture worker
   is explicitly released and joined, every ROS context stopped.
3. Existing client-only/healthy/unresponsive tests remain: no server never passes,
   graph-only never passes, responsive requires actual reply. Existing1s timeout
   completes within1.5s. Additional never-responding case with0.1s retry interval
   and0.6s total refuses; at most6requests and all pending futures removed.
4. Startup admission with real generated/hash-valid receipt: valid invokes operation
   exactly once; delayed publication waits; failed receipt, absent response, hash
   corruption, malformed wire, missing receipt/deadline, and terminal launch invoke
   zero operations. Actual typed response required; active-controller gate remains
   separate and unchanged. Exact2.2/0.6/1/1.5s fixture bounds are test workload
   limits only, not adopted production SLA.
5. Existing launch/controller-startup, simulation release and startup-probe behavior
   tests pass. Archive every gate's source/dirty/env/commands/junit/CDRs/hash audit
   and actual terminal workers. Do not use source-text assertions as wiring proof.
6. Commit code+closest contract+tests, build complete production closure and installed
   parity check. No sim until sole slot free; a new frozen integration generation
   follows separately, with nominal three-box and recovery claims still open.

Exact finite commands, through production/run.sh and test_source.py:

```
python3 scripts/production/test_source.py -q src/luggage_gazebo/test/test_controller_manager_probe_recovery.py
python3 scripts/production/test_source.py -q src/luggage_gazebo/test/test_controller_manager_probe_recovery.py src/luggage_gazebo/test/test_controller_manager_probe_native.py src/luggage_gazebo/test/test_startup_admission.py src/luggage_gazebo/test/test_controller_startup.py src/luggage_gazebo/test/test_simulation_release.py src/luggage_gazebo/test/test_startup_probe.py
```

Baseline-only selection and exact numbered gate command/env are saved before
execution. Existing source test runner pins application sources over unchanged ROS
interfaces. Production build/check uses fresh numbered evidence and no source edits
during build/native tests. Foreign dirty source is recorded/preserved.

## Dump matrix and retention

| Boundary | Trace/trigger | Replay data/window | Limit and inspection |
|---|---|---|---|
| probe/service | every fixture, timeout or wrong verdict | actual request/reply CDR, callback order, held-response release, outcome, teardown; one fixture |32MiB; pytest/junit and CDR audit |
| startup admission | every fixture/refusal | original JSON+CDR, hashes, callback count and launch state; one fixture |32MiB; fixture replay |
| source/build | before/after | exact reference/current sources, dirty state, commands, environment, build output |128MiB; numbered manifest |

Total256MiB per unit gate; build uses existing production build cap. Retain failed
attempts and original G3. No sensor stream, simulation truth or new perception
data. Capture-health and zero drift are mandatory; incomplete failures require
instrumentation before repeating the same gate. No success-rate/latency benefit
claim without a later appropriate experiment.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_10_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261113/o_three_box_10/startup_shutdown_audit.json
- docs/status/evidence/loading_tolerance_go/20261113/startup_watchdog/
