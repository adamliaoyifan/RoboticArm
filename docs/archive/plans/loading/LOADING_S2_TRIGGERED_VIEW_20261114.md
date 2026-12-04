# Actual full-model pre-pick view recovery witness

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-TRIGGERED-VIEW
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 4f814e1daf9b0611a982f9c660fe4f9b48af968d
- depends_on: S2-VIEW-DROPOUT-FIXTURE

## Workload and freeze

One explicitly started single-box O complete-operation job,actual full Gazebo
model,ULD collision,source native2cm O,qualified Atlas and standard opening route.
One existing explicit initial-empty initialization. No caller-provided slots,GT
box geometry or fake occupied map. Ordinary sensor preprocessing/segmentation/
top estimation/contact checks and all native collision/unknown checks unchanged.
Use prior run15 measured-axis model/scene-bound fixture_config.json from
view_dropout_fixture/raw03:global48px pitch/8px squares,10degree cone. Outside
the cone only real new rendered depth is forwarded. No image with added valid
depth,planning-success switch or direct new-view/domain injection.

Explicit diagnostic recovery configuration:2extra view motions maximum,600s
shared recovery bound,16camera hypotheses from tilts15/30degrees,four azimuths,
distance scales1/1.25,depth range.26..3m,4IK seeds,information sampling16x16.
Association uses an explicitly experimental policy:5mm depth residual,RGB L2
20,bbox margin0,min64paired points,minfraction.8,max256samples. These numerical
values exercise conditional correspondence only;they are not real sensor error
calibration or production defaults. Policy provenance must state this. No
threshold change in response to a failed scored case. Only measured points/TF/
RGB may enter matching;box-static premise is user-confirmed before pickup.

Non-scored prerequisite:actual installed adapter pending-frame teardown after
ROS context shutdown must finalize evidence. Reproduce first;repair diagnostic
wiring only if it fails,then rerun focused source+installed tests/build/check
before freezing. Startup/wiring rehearsal may repeat under600s wall before the
first selected/prepare case. Save failures,change no seed/cursor. Before scoring
record exact final revision,dirty source archive,build hashes,config bytes. No
code/config/artifact changes after the first scored job;one attempt only.

## Command, deadlines and aggregation

Run production/run.sh /usr/bin/python3 scripts/production/simulation.py
--evidence docs/status/evidence/loading_tolerance_go/20261114/o_triggered_view_16
--semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1
--build-receipt <final passing build>/manifest.json --domain7 --start
--capture-physics --capture-suction-inputs
--depth-dropout-fixture <raw03>/fixture_config.json
--pickup-recovery-config <frozen experimental recovery JSON>.
Arguments above use separate --domain and7. Existing runner starts headless and
owns launch,bag,physics,client,probe;zero prior residuals/clock and exactly one
new clock,then owned stop_sim.sh and zero residuals. Same live handle until
terminal. Caller bound1500s,readiness180s,whole attempt1800s plus preflight600s.
Producer preparation/view/recovery deadlines unchanged. No speed/SLA gate.

This is a single finite deterministic positive witness,not a success-rate
estimate. Required branch sample count>=1,otherwise not_evaluated. Pass is AND:
actual selected injected frame changed>0;owner-issued unresolved-contact probe;
actual ExecutePickupViewV2 Action status4/success/submitted,motion_terminal,
may_have_payload=false,settled_stamp_valid;dispatched count in[1,2]. New actual
acquisition strictly newer than settlement and old frame;actual fixture output
outside cone unchanged;conditional unique measured correspondence accepted;
retained original placement attempted before alternatives;normal whole-operation
Action status4/success/COMPLETE/motion_terminal/no payload. Verify source/model/
map identities,qualified Atlas evidence and all CDR/archive hashes. Existing
source-change recertification stays active. No forced placement or bypass.

Raw selected G2 capture audit and fixture selected original/output audit both
complete,>=2selected acquisition identities/stamps including pre/postview.
Missing original RGB/depth/TF/regions/selected inputs or truncation makes witness
incomplete. Preserve operation functional result independently. Forbidden actual
recorded robot/loaded-box collision fails complete success;classify support and
pickup contact by phase/pair. Sampled enclosure coverage separate:>=1loaded pose
sample or not_evaluated,report max excess without interpreting it as real error.
Historical envelope defect stays open;no universal5mm relaxation. Nominal three-
box run14 remains valid and does not replace this triggered witness.

## Dump matrix and review

|Boundary|T1|Failure replay payload|Window/cap|Inspection|
|---|---|---|---|---|
|startup/source|PID,clock,stage,hash/time|launch/controller/probe logs,build/source archive,config|startup;128MiB|runner/build manifests|
|fixture/sensing|stamp/frame/axis/effect/hash|selected original/output depth,actual RGB/mask/TF/top/domain,selection events|selected1s+128frame transient;fixture64MiB,raw512MiB|fixture/raw capture audits|
|probe/view/continuation|request/query/domain/source,count/time,state|typed preparation/probe/view goals/results,IK/scene/trajectory,joints/settlement,association/information proof,retained target and ledger|one recovery+25s failure window;1GiB|decode driver/preparation/runtime manifests|
|complete operation|source/phase/events/results/time|native map/scene,selected plans,all controller/vacuum/refresh boundaries|one cycle;1GiB|typed Action audit and original-target trace|
|physical reference|stamp,pair,phase,count|separate contacts and sampled poses/SDF coverage|one cycle;512MiB|recorded-contact/containment reviewers|

Run retained cap4GiB,compressed existing streams;transient bag512MiB,fixture
128MiB. Capture overhead diagnostic only. Keep all failed cases/source/helpers,
do not overwrite or teardown before required capture is durable;runner flushes
sensor snapshot and owned workers before launch teardown. Uncaptured failure
requires instrumentation before another scored attempt. Report direct observation,
source-established mechanism and remaining hypothesis separately. Packing order,
G/O migration,broader sensor matrix and real ULD remain outside this witness.
