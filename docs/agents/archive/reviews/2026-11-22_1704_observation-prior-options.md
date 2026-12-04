# 2026-11-22 -- Observation and empty-space prior options

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the user's P1–P5 proposal against source at `3adf5eb94b8c6e524d86071bee31342c94b824e7` and public upstream references. This is a direction review, not a runnable dispatch, product change, new experiment allowance or change to historical verdicts.

Prefer evidence-targeted observation while retaining occupied/unknown semantics. Independent floor provenance blocks a floor-cell exemption or unsupported free declaration; it does not logically block observation improvements that retain these semantics. The existing goal's recorded blocked state is unchanged. Startup view selection already exists (`4c09adb5`, finite-input repair `7a69f281`); its actual coverage gain and full-cycle behavior remain unverified live. Do not describe that implementation as a completed rejection-driven observation loop.

## Findings

- g4 established an execution-time safety refusal, not an observed physical collision. Free-to-occupied updates are legitimate new evidence; the defect was unsupported initial free authorization and its preparation/execution consequences.
- Unknown-as-blocked is a conservative query policy, not an unconditional safety proof. Sensor, transform, time, geometry and environment assumptions still matter. The product's `OccupancyGrid::applyKey` integrates both hits and misses; map states are not monotonic space carving.
- Nav2's upstream `track_unknown_space=false` default does not establish a universal robotics default or authorize this loading policy. MoveIt issue3614 concerns voxel clearing delay, not the claimed unknown-space default.
- First-failure reason counts are not independent cause contributions. Counts across candidates, bindings, slots and unknown cells must remain separate. A volume_unknown reason alone does not prove that observing it will make a complete placement or motion feasible.

## Direction

1. P1: first validate the already implemented startup view selector. A later rejection-driven loop needs exact candidate/map identity and blocking unknown keys, a reachable view predicted to reveal those keys, actual post-observation evidence change, and fresh preparation/certification. Place it before pickup while no payload is held. Repeated aperture poses are not assumed to reveal occluded space. Preserve the existing action/time budget or explicitly design its replacement before dispatch; stop on no gain, repeated region/view, unavailable safe route or exhaustion. Existing preparation search receipts explicitly leave observation deficiency NOT_ESTABLISHED and cannot alone authorize this movement.
2. Keep view scoring in a focused pure module, movement/retry accounting in orchestration and occupancy updates in the existing map owner. The preparation solver stays motion-free. Do not add another map, hidden retry or speculative free write.
3. P2/P3: verified empty-cargo declarations and authoritative structural geometry are complementary. The architecture already permits an explicit initially-empty declaration with source-owned geometry/epoch provenance. An operator's cargo-empty confirmation does not certify absence of ribs, deformation or every interior voxel. Any finer prior needs a justified region, uncertainty boundary, instance/geometry/calibration/time identity, invalidation conditions and preserved sensor conflicts. Do not implement it as an all-hull reset. CAD alone also does not establish absence of cargo.
4. P4: a planned or successfully executed path does not prove all of its conservative swept volume free. Actual sweep, contact-detection limits, geometric uncertainty, payload and time validity would require a separate evidence contract. Defer free-writing from motion; retain motion records for diagnostics.
5. P5: defer chance constraints; calibrated uncertainty and risk allocation would introduce new requirements beyond the present evidence.

## Verification implications

For a future P1 change, require behavioral controls for unknown-to-observed-free with fresh admission, newly observed occupied with continued refusal, unchanged ROI with bounded termination, stale/changed epoch invalidation, retained floor occupied cells, and no observation while holding cargo. Test request/box budget accounting and g4-style preparation/execution invalidation. A view-motion pass, map revision increment or global free-cell increase alone is not an effectiveness criterion. Then use a new frozen rehearsal and full-cycle/original3 evaluation before mixed-sequence capacity exploration. No new live task is issued by this review.

## Pointers

- `docs/status/evidence/packing_admission_repair/20261122/ENGINEERING_STATUS.md`
- `docs/status/evidence/packing_admission_repair/20261122/BLOCKED_AUDIT.md`
- `docs/architecture/real_scenario.md`
- `docs/architecture/production_orchestration.md`
- `src/luggage_gazebo/luggage_gazebo/operation_cycle.py`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `src/uld_occ_observer/src/occupancy_grid.cpp`
- [OctoMap official model and update semantics](https://octomap.github.io/)
- [Nav2 costmap source](https://github.com/ros-navigation/navigation2/blob/main/nav2_costmap_2d/src/costmap_2d_ros.cpp)
- [MoveIt issue3614: voxel clearing delay](https://github.com/moveit/moveit2/issues/3614)
