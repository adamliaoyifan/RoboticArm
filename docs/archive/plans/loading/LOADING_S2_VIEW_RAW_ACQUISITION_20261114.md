# Full-model exact selected-input acquisition before triggered view recovery

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RAW-ACQUISITION
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 45ce20f4b42b42a1c90de3a3cd2536f62b3fb337
- depends_on: S2-VIEW-INPUT-CAPTURE

## Purpose and frozen workload

Raw characterization first control has an8ms missing future TF bracket in the
old selected window. Unit tests prove optional exact consumed-input capture;
actual full-model acquisition is not yet demonstrated. Execute one healthy
ordinary O whole-operation cycle with --capture-suction-inputs and separate
physics capture,then use the selected immutable raw acquisition for baseline
parity and the seven declared offline control/dropout cases. This is a bridge
to real triggered recovery,not a substitute for that pending gate. Parent O
floor/floor/stack job14 remains the three-box nominal witness; no new packing
order,perception/margin policy,depth fault or observation motion in this live run.

Current full-model/profile identity must equal run14's actual runtime model and
scene; default whole-operation entry,actual rendered RGB-D,source O/native2cm,
qualified Atlas,existing opening routes/full native collision/unknown/event
barriers remain enabled. Use source deployment geometry,not historical1.5m text.
No caller slots/GT geometry/ideal OCC are fed to online consumers. Single floor
task and one explicit initial-empty initialization through existing normal driver.

## Command and environment

Build current12package closure:
scripts/production/build.sh --evidence
docs/status/evidence/loading_tolerance_go/20261114/build_39_view_input_capture

Run installed check with a fresh output. Then through production/run.sh:
/usr/bin/python3 scripts/production/simulation.py
--evidence docs/status/evidence/loading_tolerance_go/20261114/o_raw_acquisition_15
--semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1
--build-receipt <build39>/manifest.json --domain7 --start
--capture-physics --capture-suction-inputs
(The actual argv uses separate --domain and7 arguments.)

One exclusive headless Gazebo/MoveIt stack; source/hash/profile frozen during run.
Zero residual bridges/prior clock before launch; one /clock after launch. Preserve
dirty unrelated sources in build/run archive. Own all workers until terminal and
run stop_sim.sh teardown before reporting. Poll same live handle after timeouts.
No scored restart. Startup before firstcase may rehearse under600s wall clock
with durable failures and zero residuals; one cycle's existing runner900s budget
plus startup/teardown,whole witness1500s maximum. No production latency target.

## Acceptance, aggregation and evidence

One deterministic job/sample,not a production per-unit success estimate. Require
actual typed operation status4/success/COMPLETE/motion_terminal and no retained
payload; bound O source/current model,complete raw/controller/scene/trajectory/
event/map records and source hashes unchanged. Source recertification may refuse
before submission and retry under original deadlines; no bypass or new placement
after seal. Independent audit_run.py hashes_pass and functional_action_contract
complete must pass. Forbidden recorded moving robot/cargo/ULD collision fails the
witness; allowed pickup/support contacts are classified by actual pair/phase.
Containment coverage is a separate sampled result,not continuous safety or hardware
qualification; preserve historical run11+5.3216mm issue regardless of this result.

New capture metric: >=1actual selected pickup,exact instance/generation/stamp and
depth parity; audit statusCOMPLETE,all used NPZ/JSON hashes valid. Zero selected
sample=not_evaluated,no nominal/capture pass. Replay the unmodified selected input
with actual captured transform/intrinsics and unchanged current production config;
reproduce archived observed domain digest/support byte equality. The other two
controls in original three-acquisition characterization stay pending until measured.
Triggered active-view qualification stays not_evaluated here. Timing only stage
wall measurements with diagnostic overhead; no speedup/SLA/reliability claim.

|Boundary|T1|Failure/T2|Window / cap|Replay|
|---|---|---|---|---|
|startup/source|PID,clock,hash,profile,state|typed readiness/URDF/controller receipts,logs,source|startup;128MiB|runner/build manifests|
|selected sensing|stamp/identity/frame/config/hash|exact RGB/depth/mask/cargo/TF and consumed evaluator depth/transform/top/region|selected1s plus bounded existing16cases;512MiB|selected manifests + replay.py|
|prepare/execute|requests,source,IK,trajectory,events,result,time|exact CDR/gzip/private scenes/map/pages/plans/controller/vacuum failures|one cycle plus25s failure ring;1.5GiB|audit_run.py|
|physical reference|pair/phase/stamp,actual dimensions|separate captured contact ledger and sampled collision-SDF pose coverage|one cycle;512MiB|reference audits,never online|

Run cap3GiB. Flush snapshot/physics/worker records before owned teardown,archive
every failure without overwrite. Missing/unjoinable original input/transform or
capture-health failure means incomplete evidence; instrument before another try.
