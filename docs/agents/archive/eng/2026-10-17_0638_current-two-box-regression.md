# 2026-10-17 -- Current revision two-box prior functional rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn added and validated the manifest replay entry (progress). At clean dede7125, rebuilt luggage_planning and luggage_gazebo and ran one exclusive unscored two-box simulation with the existing rotated second-box fixture, eight fresh depth samples per view, unchanged safety policy and bounded release capture. Both actual measured priors were adopted, both boxes completed 8/8 certified motion legs, released, confirmed measured occupancy and returned HOME. Driver and wrapper exit zero, elapsed 301.447440205 seconds. This is not a speed comparison: sensing, path selection, physics and diagnostics vary and the run is unscored.

First actual box-frame grasp xyz was [0.08799809558521121, 0.010126066199188382, 0.10890242449213515] m, candidate C068_034, slot c016_004_f0_h0. Second was [0.020222061780516536, -0.0014423768244263748, 0.10990926785563704] m, candidate C032_054, slot c017_012_f0_h0. Native final XY errors were 6.755767 and 8.723564 mm; Z errors -0.878629 and -0.871582 mm. Prior preparation took 7.108773 and 9.444177 seconds, both cache misses. These are measured successful offset picks, not a central-grasp failure/recovery comparison.

Exact CDR chain audit verifies selected prior target equals Select target, admitted actual attachment is preserved, request ordering and all eight executed legs per box, and map handoff 33 -> 36 -> 39 with distinct snapshots. Separate physics-only registration audit reconstructs the frozen model pose within 1e-9 and finds release position errors relative to registered goals 0.018268/0.020285 mm and rotation errors 0.000196483/0.000126954 rad; native acceptance errors above remain unchanged. Functional rehearsal summary passes 2/2. No diagnostic truth supplied planning inputs.

Owned simulation was stopped before auditing. Dedicated-domain inspection is empty and saved. Original-target F1, actual-deployment F2, pre-frozen repeated F3 and formal paired performance remain incomplete; no gate was retroactively scored. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/current_cycle_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/current_cycle_fixture01/build.log`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/result.json`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/cycle/prior-functional-evidence.json`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/two_box_audit.json`
- `docs/status/evidence/placement_prior/g1/current_two_box_cycle01/domain_after_audit.json`
- `docs/status/evidence/placement_prior/g1/current_cycle_audit01/physical_audit.py`
- `docs/status/evidence/placement_prior/g1/current_cycle_audit01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
