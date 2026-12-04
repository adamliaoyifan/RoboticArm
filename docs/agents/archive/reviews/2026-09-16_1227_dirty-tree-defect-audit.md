# 2026-09-16 -- Dirty-tree defect audit at 12dd654

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Recorded an independent dirty-tree audit at `12dd65459c24c4d7b281076198a85765a020cabe` (no files changed, no sim). Spot-checks in this session confirm the hardware single-goal, CPS error-as-busy, RGB-D tolerance-then-relabel, CameraInfo substitution, disabled motion gate, and BIN_FULL mislabel defects. This inventory supersedes the S1 pass on preprocessor slop: `sensor_data_pipeline.md` requires the four camera products of one acquisition to share an exact primary stamp. No eng dispatch.

## Acceptance

- Findings stay findings until a later generation names metrics, tests, dump matrix, and `dispatch_ready: yes`.
- Tracked architecture README exceptions are not re-listed as new defects.

## Risks

- Several tests currently encode the defective pairing, CameraInfo fallback, BIN_FULL label, and 100% limit clamp; those suites must change with the product, not be used as freeze-the-bug oracles.
- Item 3 cites the 80% command-side cap from `docs/agents/reviews/2026-09-15_2158_elfin-real-trajectory-control-review.md`, not `docs/architecture/`.

## Pointers

- `docs/agents/discuss/2026-09-16_1227_dirty-tree-defect-audit.md`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/architecture/container_geometry.md`
- `.cursor/rules/debug-evidence.mdc`
- `docs/agents/reviews/2026-09-15_2158_elfin-real-trajectory-control-review.md`
- `docs/agents/reviews/2026-09-16_1043_struct-review-rollup.md`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/trajectory_executor_node.py`
- `src/luggage_perception/luggage_perception/sensor_preprocessor.py`

## Confirmed this session

- Goal accept does not reject an in-flight execute. Reentrant group plus `_cancel_flag.clear()` at execute start can interleave goals and drop the first cancel.
- `HRIF_IsBlendingDone` with `nRet != 0` is treated as not-done, which sets `saw_busy` and can advance the waypoint queue; last-point wait has no error deadline.
- `clamp_movej_profile` returns the controller minimum with no 80% margin.
- `_try_emit` uses `nearest_ns` with `camera_pair_tolerance_sec`; `_nearest_info` allows 1 s age and substitutes color/depth CameraInfo.
- Default `sensor_preprocessor.yaml` sets `motion_gate.enabled: false`.
- `solve_placement` labels invalid size and no-candidate as `BIN_FULL`.

## Proposed waves (not dispatched)

- HW: defects 1-3, executor single-goal ownership, CPS fail-closed, 80% preflight.
- PRE: defects 4-6, exact four-product stamp, no CameraInfo swap, motion gate on in reachable profiles.
- GEO: defects 8-9, `geometry_hash` on cargo map, `PLACE_CANDIDATE_EXHAUSTED` distinct from `BIN_FULL`.
- EVAL: defects 7, 10-16, TF interpolation, isolated MoveIt scene, evidence, install.
- HYG: defects 17-19, package.xml, COLCON_IGNORE, agent-contract notes.
