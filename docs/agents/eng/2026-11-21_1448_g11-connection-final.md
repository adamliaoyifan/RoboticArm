# 2026-11-21 -- G11 final bounded direct connection

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G11-CONNECTION
- base_revision: 01c00dce84b528ef151710306be46e190b7833e6
- started_at: 2026-11-21T14:27:55+08:00
- completed_at: 2026-11-21T14:46:55+08:00

## Summary

PASS_SCOPED_CONNECTION_REPAIR at2ec2adb9dec8e15d441216e1e5ae19ef4bcd3822: dense constrained direct proposal before original OMPL pipeline, shared budget/state cap, existing whole-chain certification unchanged. Full product pending.

## Requirement

Generation2 qualifies final production policy under exact43 archived requests and safety/path-quality controls. No cache/budget/candidate change or scored run.

## Changed

- src/luggage_planning/src/snapshot_joint_path_node.cpp: full-scene direct proposal and disjoint phase diagnostics; restore original pipeline interpolation/smoothing after rejected experiments.
- src/luggage_planning/test/test_snapshot_joint_path_native.py: direct success, midpoint collision then detour, existing constraint/identity/limits behavior.
- src/luggage_planning/README.md and docs/architecture/placement_prior.md: actual ownership, timing and safety semantics.

## Verification

Final43:21 valid,22 DEADLINE,19 direct; six original incomplete edges now valid, two original successes not reproduced. All21 independently validate in original full scene plus FK constraints; obstacle negative rejects. Native fixtures12 pass; state-cap/nonfinite/model-identity negatives pass. Installed684 pass,1 named historical optional deselection; build15 packages exit0/concurrent_changes=[]; install286/286; agent contract pass. G2 actual71 native calls, G1 corrected144, total215/256; no Gazebo/physical motion/full Prepare/scored sample. All owned native processes exited.

## Result

Pass limited to measured connection repair and offline controls. No complete archived aperture chain, no full Prepare/cycle or population reliability/path-quality improvement established.22 remaining DEADLINE and two unreproduced successes remain explicit risks. Final binary byte-identical to independently validated replay; exact source/dirty/build linkage retained.

## Pointers

- docs/status/evidence/g11_connection_repair/20261121/REPORT.md
- docs/status/evidence/g11_connection_repair/20261121/native_call_ledger.json
- docs/plans/G11_CONNECTION_REPAIR_G2_20261121.md
- docs/agents/discuss/2026-11-21_1427_g11-connection-repair-g2.md
- docs/plans/G11_DIRECT_CONNECTION_ACCEPTANCE_20261121.md
