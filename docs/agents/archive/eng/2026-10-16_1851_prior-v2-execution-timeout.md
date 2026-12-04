# 2026-10-16 -- V2 adapter omitted configured execution timeout

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

depth_lowview02 failed before driver startup with the known gz_ros2_control
URDF request stall; timeout 60s, preserved and cleaned. Identical retry
depth_lowview03 reached certified additional observation execution. Exact
trajectory duration 78.051717909s; controller reports SUCCEEDED, but V2 action
returns ExecuteTrajectory timeout and no low-view depth is acquired.

Source establishes second timeout layer: node default execute_timeout=90s,
but handle_plan_v2 did not forward it; executor silently used default 45s.
Commit 9b477d08 forwards node configuration through adapter to executor.
No configured timeout, trajectory or safety limit changed. Six focused tests
including 12.5/90s forwarding and build pass. Live rerun still required.

Additional evidence issue: depth_multiview01 spawn log reference mesh height
0.237m versus online perception height 0.447169856m. Top at world Z1.107258
implies detected support Z0.660088. This is an offline reference discrepancy,
not authorization to substitute GT geometry. Need exact support/height
diagnosis before claiming functional placement. No root cause asserted yet.

All own simulation stopped and domain scan empty. CORE/F1-F3/performance remain
incomplete. Next verify repaired observation execution and diagnose measured
box height/support; preserve all safety and measured-input requirements.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_lowview02/result.json`
- `docs/status/evidence/placement_prior/g1/depth_lowview03/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/depth_lowview03/prior-v2-timeout-tests.log`
- `docs/status/evidence/placement_prior/g1/depth_multiview01/geometry_discrepancy.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/motion_v2_service.py`
