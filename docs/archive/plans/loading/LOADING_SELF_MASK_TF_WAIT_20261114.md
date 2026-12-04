# Bounded exact-acquisition TF waiting at the shared self-mask boundary

Parent LOADING-TOLERANCE-GO-20261113; S5-SELF-MASK-TF-WAIT generation1;
base/plan4c6dd4dc13d533ff63a08e4ceafc5c44a09c17c9; owner eng/codex/gpt-6;
depends S5-MIXED-LOADED-DIAGNOSTIC. Cause evidence o_mixed_loaded_diagnostic_01:
89original final-window LiDAR clouds/statuses and973continuous refusals require
future extrapolation; typical dynamic TF lag40ms, observed TF interval50ms.

## Design and invariants

Add a focused bounded pending-cloud queue module. Per-sensor lanes avoid one
missing sensor TF blocking camera. The node polls exact-stamp readiness without
blocking its executor, then runs its unchanged full shape/payload filter. Preserve
original header/data/fields/acquisition-time payload history. No latest-TF,
extrapolation, synthetic transforms, sensor stamp rounding, geometry/margin/fusion
or map-age change. Unresolved acquisition payload barriers remain refusals.
Check every robot collision body's transform and any active payload tool frame.
A late cloud whose deadline expired is never revived by a later transform.

ROS parameters (resource/scheduling bounds, not spatial tolerance or real-error
claims): tf_wait_timeout_s0.2 (four observed50ms publication periods initial dev
budget), tf_queue_size8 per sensor, tf_queue_max_bytes16777216 per sensor,
tf_poll_period_s0.01. Validate positive finite wait/poll/count/byte limits. Expose
in diagnostics/docs; timeout/overflow/oversized drops identify original sensor,
stamp and explicit reason. Poll and payload service stay in serialized node
executor; TF listener may fill its thread-safe buffer independently. Queue owns
only bounded cloud references, no alternate geometry or motion authority.

Humble installed MessageFilter header has registerFailureCallback behind#if0;
a small explicit queue preserves required per-cloud timeout/overflow evidence.
Do not introduce opaque unobservable drops or vendor modifications.

## Decision-complete module acceptance

Before production edit, add delayed-TF actual-node test and run against current
installed binary with OBSERVER_SELF_MASK_EXECUTABLE explicitly set. Required
baseline failure: exact target cloud gets immediate REFUSED and is not output
when its needed TF arrives later. Preserve logs/config/status/argv, no Gazebo.

After repair, run existing test_observer_self_mask_native.py and new focused
actual-node tests with same explicit binary and isolated domain180 (exclusive
within this test command). Required cases, each>=1:
1. Delayed dynamic TF: original target cloud absent before delayed TF, emitted
once after arrival, original header/layout retained, point classification matches
the transform at acquisition rather than older/latest geometry.
2. Missing TF: no output, TF_WAIT_TIMEOUT original sensor/stamp, then late TF
cannot revive expired cloud.
3. Queue overflow/count and oversized bytes: bounded explicit refusal, no invented
output; pending queues for lidar/optical independent, valid other sensor proceeds.
4. Every collision body required, zero acquisition/invalid layout still refused.
5. Existing actual shape-origin/intensity filtering and acquisition-time pending,
confirmed payload, release and delayed attached-cloud ownership remain unchanged.
6. Invalid wait/queue/poll parameter sets refuse startup (parameter matrix).

Use event-based ordering to distinguish an output before vs after delayed TF, not
a success-rate claim. Test helper polls bounded5s diagnostics, fixture timeout
configurable for deterministic tests. At least one valid/delayed/timeout/overflow/
other-sensor sample required; missing witness not_evaluated. Finite AND per case,
zero failure/error/skip after repair; no per-unit reliability inference.

Broaden once to existing observer depth/lidar and production source-selection/
launch tests. Freeze exact collected inventory and source vs installed origins;
source/install 0fail/error/skip, explicit native gate no skips. Rebuild whole
production closure through scripts/production/build.sh --evidence .../build87,
require source_before==source_after and relevant installed owned files byte-
identical; root script qualified separately. No source edits during build/live
fixture. Preserve foreign dirty baseline; commit only owned code/doc/tests.

## Evidence and following integration

.../20261114/self_mask_tf_wait/ stores exact revision/dirty/env/argv, baseline
failure and all fresh test attempts/JUnit/node logs/TF/cloud/status CDR/config,
source archive and build receipt. Max256MiB plus shared build receipt. T1 per-cloud
input identity/readiness/drop/wait; T2 any timeout/unexpected output freezes fixture
TF/input/output/status, stage timings, node log and teardown. Missing diagnostic
bundle makes failed evidence incomplete. Native tests terminate their own node
and executor; no simulator. Next separate non-scored startup and full mixed
floor/floor/stack regression at frozen repair revision. No mixed acceptance or
speedup claim from this module gate alone. Parent G lifecycle/three-box and
independent efficiency/full acceptance remain open.

## Qualification completion

Final build88 supersedes build87 after an explicit malformed-input test was
added and unused import removed. Same acceptance, 125 source/install tests each
pass, zero skips. Earlier attempts retained. See self_mask_tf_wait/REPORT.md.
