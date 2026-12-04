# S2 simulation pickup workspace wiring repair

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-SIM-WORKSPACE-WIRING
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: d795292f67bc91e006968db906a07efe0373948b
- depends_on: S2-PRESELECTION-CAPTURE

## Measured defect and scope

Attempt17 captured cargo bbox but empty semantic cargo mask. Exact stored mask /
depth replay reproduces empty cargo. Same-stamp TF + frozen URDF reconstruct
workspace plane intersection[.5336862,.5967772];old static center[-1,0] rejects,
selected scene platform[.559,.600] accepts with unchanged .65m radius.
See O_TRIGGERED_VIEW_17_REPORT.md. Per-frame live accept_reason unrecorded.

Repair simulation composition to pass selected scene platform top center,world
frame,half extents and plane Z to semantic segmenter. Keep configured margin,
confidence and all perception/planner/recovery algorithms unchanged. No box GT.
Missing/disabled platform means no platform-specific acceptance predicate rather
than stale default geometry;unsupported nonhorizontal platform gets named error.
Retain horizontal-platform semantics;yaw rotates a rectangle but existing max-half
radial predicate is yaw-independent. Do not redefine it in this unit.

Add actual tracked detector input cloud,color intrinsics and segmenter stats to
enabled diagnostic-only bag;normal runner topics unchanged. No new generic node
capture/collision gate. Document parameter provenance. Do not edit packing policy.

## Acceptance and exact procedure

One finite offline behavioural suite,one repeat per source/installed mode;AND over
named cases below encodes deterministic wiring correctness,not a reliability or
performance estimate. All cases must execute,zero failure/skip. Missing imports
or samples => not_evaluated;never treat text assertions as launch wiring proof.

1. Current deploy scene resolves to platform center[.559,.600],plane .86,half .5;
   changing translation/height/size/yaw in an in-memory scene changes parameters
   from the same source without code constants. Nonzero translation Z included.
2. Disabled platform disables platform predicate;invalid tilted platform refuses
   explicitly instead of approximating horizontal plane. No margin override.
3. Replay captured stamp39864000000 and real bbox with saved optical transform:
   unchanged predicate rejects legacy center,derived scene parameters accept.
   Existing out-of-workspace bbox still refuses. No synthetic cargo added online.
4. Evaluate actual sim launch segmenter Node parameter construction with selected
   scene and assert ROS parameter values,not source spelling. Verify launch helper
   is invoked by actual composition. Hardware entry unaffected.
5. Diagnostic enabled topic list contains exact semantic/instance/Yolo/tracked+
   untracked cargo/color-info/stats;default topic list remains unchanged.
6. Focused source tests via scripts/production/run.sh /usr/bin/python3
   scripts/production/test_source.py src/luggage_gazebo/test/test_simulation_pickup_workspace.py
   src/luggage_gazebo/test/test_operation_launch.py scripts/production/test_simulation.py -q.
   Reuse existing focused cross-package test fixture paths;preserve failed-case
   inputs/outputs to workspace_wiring/cases with source hash/command/count/timing.
7. Build with scripts/production/build.sh --evidence fresh build46 receipt,
   check_install all pass;repeat same suite with installed application imports,
   relocated module+actual launch origin/byte check. Source drift=[];only owned
   source files staged in scoped commit. Build failures preserve logs and repair.

No Gazebo job in this unit. Actual triggered-view qualification requires a new
frozen generation after this fix;zero actual Action samples => not_evaluated.
Keep attempt16/17 failures and missing fields intact. No real-error inference.

## Evidence budget

workspace_wiring under docs/status/evidence/loading_tolerance_go/20261114:
command/environment/revision/dirty state,before/after source,source+installed pytest
logs,count/duration,actual resolved Node params,predicate input/output and hashes;
failed units preserve bounded per-case RGB-D-independent numeric/typed fixture.
128MiB offline gate cap;build/install logs separate. No infinite loops/live retries.
