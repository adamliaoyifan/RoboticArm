# G8 optical receipt audit

Decision: the counters are functioning. G8 records real absence of in-domain optical ray evidence at the archived executed pose. This is consistent with startup remaining at pickup after the first requested view motion was refused; it does not establish that the intended ULD-facing optical configuration is broken. No optical counter repair is supported. No simulator, ROS node, or service was launched, and no product files or archived evidence were changed.

## Exact observed inputs

Archive: `docs/status/evidence/g8_snapshot_cache_repair/20261120/claude_eval/coverage1`. The read-only SQLite audit covers `sensor_window_0.db3` through `sensor_window_4.db3`, topic `/uld_occ_observer/receipts`, with all bag SHA-256 identities, receipt CDR SHA-256 identities, stamped values and replay identities preserved in `receipt_audit.json` next to this report.

- 355 `d555:INTEGRATED` receipts: every receipt has `raw_points=accepted_points=57394` and `free_keys=hit_keys=changed_keys=occupancy_changed_keys=0`.
- 294 `livox:INTEGRATED` receipts retain `free_keys=24741, hit_keys=9`; later `changed_keys=0` reflects saturated probabilities. Thus a zero changed count alone does not mean no admitted rays.
- Separate admission refusals: 121 `d555:QUEUE_FULL` and 55 `livox:QUEUE_FULL`. These must not be mixed with INTEGRATED observations when interpreting zero counts.
- The driver's generic `0076_failure_map_receipt.cdr` is a **livox** receipt, not an optical receipt. Its archived SHA-256 is `b87054187eadc7975391fb3c5d220238fcf2a11e3dd661f9ab67b406e5fa7237`; it reports INTEGRATED, stamp 35400000000, map revision 5, observed revision 643, free 24741, hit 9, changed 0.

The driver manifest's stage `observe_uld_aperture_aim` is `refused`, reason `RuntimeError:OBSERVE_MOVEIT:-6:ACTION_STATUS:6`; no box completed. The receipt audit itself does not establish the motion refusal's cause.

## Producer, transport, consumer and meaning

1. `src/uld_occ_observer/src/observer_node.cpp:340` obtains `container_link <- optical_frame` TF at the cloud acquisition timestamp, then `convert` at line 195 decodes actual PointCloud2 XYZ.
2. `src/uld_occ_observer/src/observer.cpp:109` applies depth filtering and container transformation; `accepted_points` at line 127 counts surviving finite/depth-qualified sensor points. It does not count active-domain points or rays.
3. `src/uld_occ_observer/src/occupancy_grid.cpp:74` traces rays and admits only active-domain free cells. Occupied endpoints additionally must be contained and active. `collect` removes occupied keys from free keys before reporting disjoint sets. No active-domain intersection can legitimately leave both sets empty even with many accepted input points.
4. `src/uld_occ_observer/src/observer.cpp:135` assigns `free_keys` and `hit_keys` unconditionally from these key sets. They are not optional profile diagnostics. `changed_keys` at line 159 counts probability mutations; `occupancy_changed_keys` counts newly known cells or changed occupied/free classification. `occupancy_grid.cpp:199` suppresses probability writes already at their clamp, so nonzero key sets can coexist with changed=0.
5. `src/uld_occ_observer/src/ros_adapters.cpp:67` copies those fields directly into UpdateReceipt. There is no transport-side reinterpretation.
6. `observer.cpp:170` increments map revision only after mutation but increments observed revision for every integrated frame. `observation_ledger.cpp:73` and `observation_terminal.cpp:13` treat INTEGRATED as completed; `snapshot_wait_board.cpp:39` checks completion, epoch, revision and freshness. These are processing/completion semantics, not promises of ULD coverage. The observed-only initialization check in `src/luggage_gazebo/luggage_gazebo/operation_initialization.py:45` is similarly map freshness/provenance qualification, not per-sensor coverage. The owner readiness function separately requires known cells (`observer_node.cpp:487`); LiDAR provides them in this archive.
7. `scripts/production/lidar_evidence.py:383` requires a positive free+hit count for its LiDAR acquisition join. It does not certify optical coverage and does not infer utility from changed count alone.

## Offline actual-producer experiment

Reproduce from workspace root:

```sh
scripts/production/run.sh python3 docs/status/evidence/g9_view_repair/20261120/audit_receipts.py
```

The script decodes actual admitted optical clouds at 595000000 ns and 35706000000 ns, reconstructs acquisition-time TF from recorded `/tf` and `/tf_static` using tf2, and invokes the installed production `observer_cli` with the archived owner geometry/config. Both optical origins are container-absolute `[-2.100811328111726, -0.0024837649758023828, 1.8428496987336065]`. Each actual input reproduces **INTEGRATED / free=0 / hit=0 / changed=0** exactly. Assertions also compare raw/accepted counts and config digest with the original receipt. The CLI exits 0 in both runs.

A labelled synthetic positive control changes only the optical origin to interior `[0, 0, 1]` with the same exact recorded points/rotation, distinct timestamp and observation ID. The same producer reports **INTEGRATED / free=11022 / hit=0 / changed=11022**, with profiling disabled. This control establishes that actual producer counters respond to in-domain traversal; it is not observed geometry, a feasible camera pose, an intended view, or sensor performance evidence.

The archived config SHA-256 is `0347497e157e16592c1cf6b14abf9295d4c7262ccc1b7e223d0b429a1e9e3cb5`; geometry SHA-256 is `c2912984be7de04c10ba1ec26a29cfb2d509d9fab2e4f7d27ba13183f99f5972`. Replay config digest equals the actual receipts' `42f7ad854005351484321381cbdd2ab43e135611381653d298c82f86e12a8c56`. The installed CLI SHA-256 is `ea81a1c8dcf9362f450c4ea57e2aa6f63ed84249281df2f0cf4dafba5a5a3611`. Exact arguments, source hashes, CDR hashes, TF-input hashes and responses are in `receipt_audit.json` and `optical_replay_{0,1}*`.

## Scope and remaining uncertainty

The replay starts a fresh offline store, rather than recreating all interleaved LiDAR history. That is sufficient for comparing free/hit scan sets; zero scan sets necessarily yield zero mutation in either store. Only two optical clouds were replayed; all 355 actual integrated receipt counters were audited. This was a delegated read-only unit; root owns the task claim, integration role note and completion. Concurrent workspace HEAD moved from assigned `d4c92b1b` to `0731bc05a94d36a651165b31bded4c9df910c308` by the final audit; exact inspected source hashes and installed binary identity are preserved instead of assuming HEAD alone identifies the executable.

No executed ULD-facing view was available in this failing startup to evaluate optical coverage there. Mid360 provides nonzero in-domain evidence at the archived pickup pose; these counters do not establish enough corridor coverage, better planning reliability, lower collision scene complexity, or faster native checking. The root repair should address the demonstrated startup/view refusal and preserve per-sensor receipts in its next qualified capture.
