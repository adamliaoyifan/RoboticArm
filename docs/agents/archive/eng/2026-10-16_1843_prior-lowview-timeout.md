# 2026-10-16 -- Lower view route duration exceeds caller response wait

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Localized depth_multiview01 contacts to deep lateral tool space and payload
floor region. An offline axis-aligned payload scan of 532 central/inner XY
positions finds no clear placement under measured unknown voxels and existing
0.05m margin (not hull/EEF/path certification). Added lower view IK profile at
a06ac34f: 11 of 24 solves succeed, 9 pass native full-robot endpoint collision;
two self/base/pedestal collisions excluded.

Non-scored depth_lowview01 uses candidate camera intents 2 and 15. Initial
observation succeeds. First additional route plans and certifies (342ms),
controller accepts execution, but caller times out before completion. Exact
certified trajectory has 58 points and duration 77.311627469s; existing client
wait is 60s. This is not evidence the target is unreachable. No low-view depth
acquired, no pickup. Preserved all boundary CDR, bag and logs before teardown;
dedicated-domain scan empty afterward.

Commit 4e23708e derives certified observation response wait as trajectory
duration plus existing configured response overhead, without changing action
trajectory, speed/acceleration, collision, planning or certification budgets.
Rejects empty/nonmonotonic duration input. Build and 17 focused tests pass after
92d02751 updates old bootstrap test doubles with required scene identity.
Live rerun with corrected wait remains pending; do not claim successful lower
view acquisition or full placement. CORE/F1-F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/depth_multiview01/contact_regions.json`
- `docs/status/evidence/placement_prior/g1/depth_multiview01/payload_coverage_scan.json`
- `docs/status/evidence/placement_prior/g1/observation_ik02/result.json`
- `docs/status/evidence/placement_prior/g1/observation_ik02/collision.log`
- `docs/status/evidence/placement_prior/g1/depth_lowview01/trajectory_diagnosis.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/luggage_gazebo/observation_execution_budget.py`
