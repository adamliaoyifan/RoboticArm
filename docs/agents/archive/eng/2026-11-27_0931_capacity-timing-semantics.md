# 2026-11-27 -- Capacity timing semantics

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only clarification of frozen G7 timing; no product edits or additional runs.
Driver stages use host `time.monotonic()`. Preparation includes observed pickup
input acquisition/map ownership and the preparation RPC: proposals, admission,
IK, local paths, global connections, certification and incumbent improvement.
Initial ULD entry survey is a separate stage. Optional pre-pick recovery belongs
to preparation when exercised; it must not be inferred from the stage name.

Execution covers the complete action, including admission/revalidation,
attachment/release effects, trajectory dispatch and post-place observations.
Return to pickup is separate. G7 coverage1: prepare586.305s, execute260.207s,
return18.886s. Six main trajectory dispatch-to-terminal intervals sum85.878s;
three observation motion intervals sum58.951s. These intervals include action
overhead and are not pure physical movement measurements. Post-place stages
total82.247s, including those observation motions. Do not add nested intervals.
ROS stage timestamps and commanded trajectory durations are distinct from host
elapsed time; simulation speed must be measured over the corresponding interval.

First complete plan26.455s versus556.510s subsequent improvement in coverage1
shows optimization scope in continuation and scoring. Connection213calls occupy
391.872 host-union seconds versus local21calls/6.065s. These are preparation
subintervals, not extra cycle time. A different stop/selection policy's capacity
effect remains untested. Unknown-space sensing and candidate search are different
activities; no inference that more preparation time means more sensor coverage.

## Pointers

- `docs/status/evidence/compact_capacity_exploration/20261126/evaluation_g7/audits/coverage1/timing.json`
- `docs/status/evidence/compact_capacity_exploration/20261126/REPORT.md`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `src/luggage_gazebo/luggage_gazebo/operation_pickup.py`
- `scripts/production/timing_report.py`
- Frozen source inspected at `/tmp/elfin-compact-capacity-20261126`, product `a876aff658416524b6d6091e62be8cbb4c6b6faa`.
