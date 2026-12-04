# 2026-11-29 -- Physics CPU GPU and planning bottleneck explanation

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only response to user question; no simulation launched, frozen product untouched and capacity stays paused. Current Gazebo6 default DART rigid-body physics uses CPU; actual runtime rendering is OGRE (launch override), GPU lidar library loaded, NVIDIA renderer gate and survey GPU use retained. Do not infer actual OGRE2 from the SDF alone. Official Gazebo6 physics plugin documentation corroborates default engine and custom backend integration. GPU rendering already present; switching physics/planning to GPU is a separate implementation, not an existing enable switch.

For1/5/10ms preparation668.773/678.330/674.589s dominates each cycle65.8/77.9/78.9%. Initial placement generation1.973/1.821/1.741s; repeated scene/prefilter about10–12s; connection and apertureIK large measured sub-stages, with overlaps/remaining uninstrumented cost explicitly not added as total. First certificate133–155s then520–531s improvement. RTF about1 at target1; current limiting factor is own search policy/motion planning, not demonstrated slow physics. No claim of GPU acceleration or reliability improvement.

## Pointers

- docs/status/evidence/physics_step_performance/20261129/bottleneck_explanation01.json
- docs/status/evidence/physics_step_performance/20261129/cycle_summary01.json
- docs/status/evidence/physics_step_performance/20261129/REPORT.md
- build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_gazebo/worlds/airport_loading.sdf
