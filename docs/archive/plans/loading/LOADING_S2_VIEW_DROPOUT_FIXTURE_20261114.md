# Optional simulated depth dropout for actual pre-pick recovery qualification

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-DROPOUT-FIXTURE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: a51115650bd543263e47bc79391234c29f19e5b1
- depends_on: S2-VIEW-INPUT-CAPTURE

## Measured input and boundaries

Full-model run15 exact consumed depth/component/top/suction replay reproduces the
selected observed-domain digest. Offline pitch48px/side8px holes inside its actual
region remove1280valid samples and produce an actual production unresolved contact
with73unproven cells,188missing footprint pixels and16camera hypotheses. Their
optical axes differ12.99..32.01degrees from the actual acquired camera axis. This
is a measured deterministic fault workload,not hardware noise/error calibration.

Add a default-off sensor fixture in luggage_gazebo only,after existing canonical
metres-to-mm conversion and before normal preprocessor ingestion. Configuration
is explicit JSON: schema,source model/scene identity,reference observation/hash,
world/optical frames,unit reference optical axis,pixel pitch/square side and active
axis cone. Live experiment will use48/8px and10degrees,with reference axis derived
from run15's actual consumed transform. Ten is below every measured proposed
axis change;it is an experimental switching condition,not a perception tolerance.

For each actual image use exact-acquisition TF;inside the declared cone set only
periodic pixel squares to0 across the image,leaving existing unknown0unchanged.
Outside the cone forward the original actual rendered data byte-for-byte. No
pose/box truth,semantic contour,depth synthesis,quality threshold,grasp,placement,
collision margin,map initialization,planner or hardware node change. Sensor
fixture never observes planner success or changes state to manufacture recovery.
Reference axis is explicit measured input,not inferred from desired trajectory.

ROS adapter waits non-blockingly for exact TF in a bounded queue:5images,0.5s
maximum wall wait,20ms timer. Missing/overflow TF passes original canonical frame
with explicit non-injection reason;it cannot be counted as a triggered sample.
No nearest/latest TF. Disabled mode creates no TF/fixture subscriptions or timer.

## Evidence and runner integration

Own fixture configuration is frozen under the run and SHA256 recorded before
launch. Compare its model/scene binding with actual launch.json before any started
driver. Optional flag requires explicit --start and --capture-suction-inputs;
readiness mode alone cannot install a fault. Normal absence is unchanged.

Per-image T1:actual stamp/frame/axis,cone angle,active/reason,changed count,input/
output hashes. Preserve original canonical input and actual fixture output in an
128frame/128MiB ring. Pin exact frames when the existing selected suction capture
publishes its saved stamp;read only bounded selection_events.jsonl. Selection
events affect diagnostics only,never injection. Exact selected before/after NPZ,
identity and hashes retained;missing ring frame is incomplete evidence. Flush
final selections/counters/trace on owned node teardown. Trace cap32MiB with
explicit truncation status;selected cap16frames x2MiB compressed budget32MiB.
Total fixture retained64MiB plus128MiB transient ring,not a performance benchmark.

Runner records/audits fixture summary after owned launch termination,so capture
exceptions cannot skip teardown. Missing/truncated/selected inputs absent is
capture-incomplete,not task infeasibility. Functional Action results stay intact.
Controller/physics/source/perception boundary dumps remain unchanged.

The started diagnostic client's outer timeout currently accounts for ordinary
prepare+execute but not optional configured recovery. Include each box's explicit
recovery budget in that outer bound;readiness remains180s. Do not extend any
producer's plan/view/recovery deadline or create a production latency default.
Finite budget computation and frozen config archive are tested behaviorally.

## Acceptance and procedure before a live run

One finite AND conformance matrix,not per-box reliability. >=1sample for every
branch;absent=not_evaluated. Require0fail/unexpected skip and unchanged source
hashes. Named cases:disabled adapter identical bytes/no TF effects;active correct
grid/existing zero/no other values changed;outside cone original bytes;camera
roll alone doesn't clear optical-axis condition;invalid config/axis/schema;
actual node callback+exact TF buffer stamps emit active/inactive images with
original header;pending exact TF later arrives;timeout/overflow are explicit
passthrough;selected stamp pins actual input/output hashes;missed/truncated
selection yields incomplete;config archive immutable and bound model/scene rejects
mismatch;no-start fault rejected;outer client limits include recovery exactly once
per box and unchanged readiness/zero/disabled cases;audit failure can't skip owned
teardown. Actual run15 image must reproduce the same targeted dropout proposal
when the global grid is applied;do not use truth to validate it.

Run new core/ROS-port/runner behavioral cases plus existing depth adapter,
simulation/capture/driver/recovery regressions with production/run.sh and
test_source.py. Save exact commands,source/config archives,revision/dirty,all
boundary inputs/outputs,logs/JUnit in numbered fresh evidence directories.
Build12packages/check_install;installed test imports must resolve to the installed
fixture and actual installed depth republisher script. Commit owned changes and
nearest docs. Whole finite gate256MiB;preserve failures before retest. No scored
Gazebo or full-model recovery claim in this implementation unit.

## Next actual integration gate

Freeze a separate decision-complete single-box triggered plan after finite tests:
real owner-issued SEARCH_INCOMPLETE probe,real empty view Action+settled joints,
strictly newer real RGB-D/domain,conditional unique same-box association,original
placement first and normal complete-operation Action. Bound per-task count/time,
qualified Atlas/current full model/ULD/O and all native checks remain active.
Selected raw/fixture capture must pass,qualifying the previous single-mode repair.
Nominal run14 remains the healthy3box witness;triggered recovery,G/O,real ULD and
broader sensor/policy gates still pending. No untouched nominal rerun to hide raw15.
