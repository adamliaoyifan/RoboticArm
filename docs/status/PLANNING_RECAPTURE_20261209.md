# Isolated-domain planning input recapture

Product revision cfce33bb (same product as73844876), branch eval/planning-recapture-20261209.
Independent worktree standard build/install/log; ROS_DOMAIN_ID59. Foreign OCC replay
used58 and was not stopped or modified. Primary installation6556-file hashes unchanged.
No resource/safety threshold, placement policy, solver or observation gate changed.

## Results

17-package clean build completed. First receipt failed an obsolete semantic-asset
source option; failure retained. Corrected invocation passed, then380 installation
checks passed. Non-scored rehearsal STARTUP_READY, complete capture, zero residuals.

- run01: G0 missed historical sensor overrides. First prepare refused in2.397s:
  40813 vertical obstacle runs exceed20000. Exact measured input exported successfully.
- run02: historical lidar moving-frame integration,10Hz depth and structure-calibration
  settings restored together, not a causal single-factor experiment. Collector stopped
  because the agent created a new sibling verification script during collection.
  CONCURRENT_CAMPAIGN_WRITER retained; no pickup. This was orchestration error.
- runs/run03: dedicated campaign parent avoided sibling mutation. First preparation
  passed in631.918s; first incumbent at22.593s, last at154.180s from driver prepare
  start,8 incumbent events. These events do not imply8 distinct layout improvements.
  Accounting49.496s across1244 scans, overlapping other stages (not additive).
  Execution stopped after346.004s on BOUNDED_POST_PLACE_VIEWS_EXHAUSTED.
  Full-cycle completed count0. Capture complete; teardown residuals0.

Top coverage progressed214/475,241/475,280/475 then176/475. All below0.6.
Three views exhausted. No extra views/threshold relaxation performed. This does not
establish the cause of coverage deterioration; raw map/view boundaries are retained.

## Replay and limits

inputs03/manifest.json exports one complete measured preparation workload. Rebuilding
its measured suction context matches original domain/policy/samples digests; frozen
map fixture passes. This proves input consistency, not successful full solver replay.
Failed run01 also exports a complete failure fixture, not a substitute success.
The prospective five-case multi-box matrix remains incomplete. No second scored
three-box acquisition after the first genuine execution failure; no cherry-picking.
Historical five cases remain missing exact suction data. No speedup or50x claim.
Native529-request experiments remain independently possible; multi-case end-to-end
performance gate cannot pass with this one new successful preparation.

## Evidence

Primary root: docs/status/evidence/planning_optimization_0_4/20261209/recapture/
- build01/ and build02/, install_check.json, rehearsal01/
- profile02_changes.json; run01_map_audit.json; run02_collection_failure.json
- runs/run03/ (driver trace, runtime/execution boundaries, bounded sensor recording)
- inputs03/manifest.json, inputs03_verified.json, run03_summary.json
- primary_install_before.json and primary_install_after.json

Keep these data local for follow-up observation/calibration diagnosis; no compression,
deletion or modification of the user's teleop_jerk bags was performed.
