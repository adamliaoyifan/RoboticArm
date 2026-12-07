# 2026-12-07 -- Wave 1 joint review: ST-3A PASS, ST-3B CHANGES_REQUESTED (gen 2 dispatched)

- role: reviews
- agent: cursor-planner-reviewer
- model: gemini-4-neon
- cli: cursor
- status: done

## Summary

Two independent read-only reviews — `cursor/gemini-4-neon` (scheduler/reviewer) and blind reviewer
`cursor/grok-4.7` (agent `742a74ec`) — reached identical verdicts on Wave 1:

- **ST-3A (`8d2b39917377b57bf7a8cfe53cf0d5203f83fc06`)**: **PASS**. Configurable `[1, 64]` queue
  capacities, default `2` preserving S1/G3 contracts, `QUEUE_FULL` semantics, and `STATIC` core/io
  linkage verified. Missing Oct-2026 historical fixtures remain explicitly noted.
- **ST-3B (`68bbddda0e55556146139592b97ffed6153dafe2`)**: **CHANGES_REQUESTED** (`ST-3C` held).
  Superseded by `ST-3B` generation 2 dispatched to `eng` (`codex/gpt-6-astra`), followed by
  independent build/test/audit verification `TEST-3B` assigned to `test` (`cursor/grok-4.7`) per
  user directive (Codex edits, Grok-4.7 tests).

## Findings requiring fix in ST-3B gen 2

1. **[Blocker] Livox `PointXYZRTLT` per-point `timestamp` unit mismatch**
   (`src/luggage_perception/src/lidar_admission_and_filter.cpp:48-49`): `livox_ros_driver2`
   (`xfer_format: 0`, 26 B) writes float64 absolute **nanoseconds** (~`1.79e18`), which fails
   `stamp > now` against host seconds (~`1.79e9`). Add explicit configurable `point_timestamp_unit`
   (default `"ns"` = `1e-9`, optional `"s"` = `1.0`; never guess) and add a 26-byte float32-xyz +
   uint8-tag@16 + float64-ns@18 test fixture.
2. **[Blocker] Direct LiDAR bypasses `ObserverAcquisitionQueue`, prematurely commits `last_stamp_`,
   and performs zero-timeout structure TF lookup**
   (`src/luggage_perception/src/observer_self_mask_node.cpp:144-147,167-176,188`;
   `src/luggage_perception/src/lidar_admission_and_filter.cpp:36,62`): Route `direct_lidar_`
   through `ObserverAcquisitionQueue` (up to `tf_wait_timeout_s`), polling until `now >= end`,
   `joints_.brackets(required_begin, end)`, and stamped `structure_frame_` TF (when enabled) are
   available; report actual `tf_wait_ms`; commit `last_stamp_` only after full acceptance; add
   ROS wire tests where cloud arrives 30 ms before bracketing `/joint_states` (passes) and timeout
   (refuses fail-closed).
3. **[Major] Fully filtered empty cloud bypasses `PAYLOAD_PENDING` barrier**
   (`src/luggage_perception/src/lidar_fk_deskew.cpp:103-104,136-137`): Unconditionally check
   `payload_at` over `[begin, end]` before the point/bucket loops so empty filtered clouds during
   `PENDING` are refused with nothing published; add unit + wire tests.
4. **[Minor] Rewrite outgoing per-point `timestamp` on deskewed slices**
   (`observer_self_mask_node.cpp:185,198-202`) to `t_mid` in the configured unit so downstream
   readers do not see `t_i` attached to `t_mid` coordinates.
5. **[Minor] Require >= 2 joint samples and at least one measured segment in `JointHistory::velocity()`**
   (`lidar_fk_deskew.cpp:45-54`) so a single startup sample exactly on a raster stamp cannot
   fail-open with velocity `0`.
6. **[Minor] Bounded clock-lead handling** (`lidar_admission_and_filter.cpp:49`): wait for
   `now >= end` in acquisition queue plus explicit small configurable `max_future_skew_s` (e.g.
   `0.005 s`) before failing closed on future timestamps.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/eng/2026-12-07_1700_st3a-queue-capacity.md`
- `docs/agents/eng/2026-12-07_1715_st3b-lidar-frontend.md`
- `docs/status/evidence/lidar_stage3_20261207/st3a/summary.md`
- `docs/status/evidence/lidar_stage3_20261207/st3b/summary.md`
