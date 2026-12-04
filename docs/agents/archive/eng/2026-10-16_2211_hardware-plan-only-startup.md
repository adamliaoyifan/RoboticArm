# 2026-10-16 -- Hardware plan-only startup rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

At eb7363a86a9db3b0be38dd20b6b39b71d6e5d292, launched the actual installed hardware_pick graph on isolated ROS domain 8 with execution disabled, camera/perception off, archived strict deployment manifest and placement prior enabled. The six required service names appeared in 1.408 seconds. Actual ROS parameter queries confirm MoveIt execution false, vacuum backend stub and OCC confirmation true. No motion/planning request, joint-state replay, measured attachment or occupancy input was supplied; this proves startup/configuration only, not F2. No performance or feasibility claim.

Owned process group stopped after durable result/log capture; residuals empty. SIGINT shutdown exceptions are preserved. MoveIt logs no octomap sensor plugin, consistent with no sensor input configured; collision scene correctness was not evaluated.

Source inspection shows existing hardware driver --plan-only returns after creating/logging pick waypoints and never calls HardwarePlacePlanner.plan. A bounded exact-input replay entry through the real hardware consumer is needed for F2; its successful CLI exit cannot certify place planning. Complete F1/F2/F3 and performance remain outstanding. No product changes this turn; active goal remains incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/hardware_startup01/rehearse.py`
- `docs/status/evidence/placement_prior/g1/hardware_startup01/result.json`
- `docs/status/evidence/placement_prior/g1/hardware_startup01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/hardware_startup01/launch.log`
- `docs/status/evidence/placement_prior/g1/hardware_startup01/residuals.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
