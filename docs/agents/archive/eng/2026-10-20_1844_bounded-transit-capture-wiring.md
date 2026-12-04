# 2026-10-20 -- Bounded transit capture wiring and non-motion verification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User-directed continuation from c240a796, committed 78c8941e on satellite
agent/eng/integration-prior-g1. Implemented all three requested wiring units:
actual ExecuteTrajectory/FJT send/receive boundary capture with complete CDR,
preserved UUIDs and results; bounded asynchronous high-rate collection with
source stamps, counters and named faults; single-transit normal exit through
the existing carrying abort path with box/vacuum/evidence retained. No motion,
Gazebo, production MoveGroup/controller or scored unit was started. Historical
replay and new motion diagnosis remain unadmitted, dispatch_ready=false.

Opt-in launch routes all five action endpoints; base-only remapping was caught
bypassing the adapter in behavioural testing. Actual ROS action stubs prove
captured FJT differs from executor input when the fake MoveGroup transforms it,
and matches the downstream stub's received goal. UUIDs/results correlate.
The forwarding hop changes transport context, including downstream rejection
mapping to upstream abort after acceptance; this limitation is explicit.
It is not passive historical capture or proof of actual production connectivity.

Production pack startup, home/spawn/map gates and trial order are preserved;
opt-in hooks return before commit/clear/retry/next box. A successful first
transit observes 60 simulated seconds, then remains carrying; failures use the
existing _abort(carrying=True). Capture writer faults, including driver-side
faults propagated by run ID, trigger normal action cancellation. No SIGSTOP,
node killing, planning/speed/staging/settle or existing wait changes.

## Verification

107 passed, 3 skipped (missing historical G9/baseline evidence), one existing
xacro/Python warning. Includes 21 new wiring/exit tests and existing format,
handoff, startup and execution-budget regressions. Additional targeted probe
window strengthening: 1 passed. Both packages built/installed in their existing
copy-install mode; initial symlink-install directory conflict retained as a
compressed original log. Installed help/show-args resolved without launching.

Final synthetic 4-second workload offered 1749.98 Hz (clock1250 + joints250 +
controller250), 7000 published/received/written, zero internal drops/failures,
all source stamps checked. Callback p99 0.045115 ms, max 0.182205 ms. Independent
200 Hz execution probe: 799 callbacks inside the workload window, max gap
5.414 ms; excludes setup/drain. Queue-block, overflow and ENOSPC/open/write
fault tests preserve named errors and accounting. These are bounded synthetic
observations, not production reliability or root-cause conclusions.

## Pointers

- Commit 78c8941e; satellite /tmp/elfin-master-pack-baseline-g3.
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/capture_wiring_20261020/REPORT.md
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/capture_wiring_20261020/manifest.json
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/capture_wiring_20261020/fjt_sample.jsonl
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/diagnostic_action_capture.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/async_boundary_capture.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/diagnostic_transit_driver.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/luggage_gazebo/transit_capture_exit.py
