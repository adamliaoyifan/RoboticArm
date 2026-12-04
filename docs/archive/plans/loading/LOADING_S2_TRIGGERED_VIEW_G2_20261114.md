# Instrumented actual full-model pre-pick recovery witness,generation2

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-TRIGGERED-VIEW
- generation: 2
- owner: eng/codex/gpt-6
- base_revision: d795292f67bc91e006968db906a07efe0373948b
- depends_on: S2-VIEW-DROPOUT-FIXTURE,S2-PRESELECTION-CAPTURE

## Why supersede and what stays frozen

Generation1's single actual attempt16 ended at invalid initial PCA/domain with
0cargo points,two overlapping detections and incomplete consumed failure inputs.
Not a collision,not MoveIt planning time,not evidence of real sensor error.
Diagnostic capture and false selection inventory repaired/tested at d795292f.
No generic perception,planning,collision,timing or packing changes. Preserve
generation1 result and all original artifacts. This is a new instrumented attempt,
not an unchanged retry or a replacement passing verdict for run16.

All workload and success metrics in LOADING_S2_TRIGGERED_VIEW_20261114.md remain
required:one actual single-box O complete operation,full model/ULD/native2cm O,
qualified Atlas/opening routes,actual RGB-D,one explicit initial-empty init,no
caller slots/GT. Exact fixture JSON from triggered_view_16/fixture_config.json
and recovery JSON from triggered_view_16/pickup_recovery_config.json are copied
byte-for-byte:48/8px holes,10degree measured optical-axis cone;2views/600s;
16camera hypotheses,4IK seeds,16x16information;experimental5mm/RGB20/min64/.8/
256association policy,explicitly not production calibration. No new tolerances.

Freeze build45/source d795292f and exact input hashes before starting. During
the actual job no code/config/artifact changes. One attempt17 only. Startup
before first case may rehearse under600s wall with durable failures,zero prior
clock/residuals and unchanged hashes;never restart solely on observation timeout.
Readiness180s,started caller1500s,whole attempt1800s,producer bounds unchanged.
Own all processes and teardown before ending turn. Source/installed184 and
check_install238 are prerequisite passes,not a live recovery qualification.

## Exact command

Through scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py:

--evidence docs/status/evidence/loading_tolerance_go/20261114/o_triggered_view_17
--semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1
--build-receipt docs/status/evidence/loading_tolerance_go/20261114/build_45_preselection_capture_final/manifest.json
--domain7 --start --capture-physics --capture-suction-inputs
--depth-dropout-fixture docs/status/evidence/loading_tolerance_go/20261114/triggered_view_17/fixture_config.json
--pickup-recovery-config docs/status/evidence/loading_tolerance_go/20261114/triggered_view_17/pickup_recovery_config.json.
Actual argv uses separate --domain and7 and no trailing punctuation.

## Pass and failure accounting

One deterministic finite witness,not a per-unit reliability estimate. AND over
>=1actual injected selected frame,owned unresolved-contact probe,actual terminal
empty ExecutePickupViewV2(status4/success/submitted/settled),count1..2,new strictly
post-settlement acquisition,conditional unique measured association,retained
original placement attempted first,and actual complete-operation Action(status4/
success/COMPLETE/motion_terminal/no payload,bound current O/model). Selected raw
and fixture audits complete with>=2before/after acquisitions;all archive hashes
and final source hashes unchanged. Zero samples for a metric=not_evaluated.
Forbidden actual recorded moving robot/cargo contacts fail complete success;
allowed support/pickup classified by actual phase/pair. Sampled loaded enclosure
needs>=1pose or not_evaluated;do not conflate enclosure/functional/physical gates.

If initial observation fails again,no action metrics pass. Preserve exact first
consumed detector anomaly and corresponding pre/postfixture frame if available;
instance mask,label map,cargo cloud,RGB-D/intrinsics and actual TF at that stamp.
Known observed-empty cloud is an explicit boundary output,not invented points.
Capture missing fields remain missing;do not use latest images or interpret
FrameCapture metadata as proof its arrays exist. A surviving unselected tail
is diagnostic only. Inspect before any further live attempt. Diagnose competing
segmentation/instance/join/TF explanations from same-stamp evidence,not inferred
hardware thresholds or generic simulation tuning.

## Dump matrix

|Boundary|T1|Failure T2/window|Cap/replay|
|---|---|---|---|
|startup/source|PID,clock,hash,state,time|actual logs/readiness/build/source/config;startup|128MiB;runner manifests|
|sensor/fixture|stamp/frame/axis/effect/hash|exact before/after,anomaly references,4tail frames;128frame ring|64MiB retained/128MiB transient;fixture audit|
|semantic/detection|stamp,role,counts,reason|actual label/instance masks,Yolo,cargo cloud,RGB-D,TF,intrinsics,frame/domain;first anomaly/control plus bounded last sensor window|512MiB bag+128MiB detector;FrameCapture and exact bag extraction|
|probe/view/continuation|request/query/domain/source,count/time/state|actual goals/results,scene/IK/trajectory,joints/settlement,association/information/ledger/original target;one recovery+25s failure|1GiB;typed CDR/stage audit|
|complete operation|phase/source/events/result/time|native map/scene and all trajectory/controller/vacuum/refresh boundaries;one cycle|1GiB;typed action audit|
|physics reference|stamp,pair,phase,count|separate contacts,poses,SDF;one cycle|512MiB;contact/containment reviewer|

Run cap4GiB,existing compression,diagnostic overhead/no performance claim.
Preserve exact commands,revision/dirty/source originals/input and output bytes,
capture health and teardown. Flush owned bag/physics/fixture before final review.
Full parent scope remains actual recovery,G/O lifecycle/input alignment,packing
policy,independent Atlas/route tests,mixed sensors and real ULD qualification.
