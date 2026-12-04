# 2026-10-27 -- OctoMap update-slowness measurement (PERF-MEASURE)

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-PERF-MEASURE
- revision: 91cd5f082d824f3c6c43eece1a23a3223523ba22

## Summary

Measurement campaign on instrumentation `91cd5f08` / plan `545090eb` is complete. Product O5 remains FAIL (30k integrate P95 ~3.4–3.6 s vs 500 ms; 100k ~9.6–12.9 s vs 2 s). Instrumented-off matches old `9f1547f3`. Stages overhead ratio 0.996–0.999 (qualifies). Dominant cost is `ray_filter_dedup` unique-key insertion (~78% of inside-endpoint frames); OcTree DDA is ~1.4% and fingerprint ~0.4%. True surface cache is ~0.0003 ms; original O5 surface ~260 ms was a post-update rebuild. No ray/occupancy policy change. Named unmeasured: 100k overhead/diagnostics and optional b33.

## Commands

- `cmake -S /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer -B /tmp/observer-perf-build -DOBSERVER_WITH_ROS=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build /tmp/observer-perf-build -j8`
- `python3 -u /tmp/observer-perf-harness/campaign.py` (flock `/tmp/elfin-occ-backend-perf.lock`, 3warm+30, AB/BA workers)
- `python3 /tmp/observer-perf-harness/aggregate_reports.py` then `scripts/g3/occ_observer_profile_report.py` (exit 4 only from rehearsal n<30)

## Evidence

- `docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/BOTTLENECK_REPORT.md`

## Result

- pass

## Pointers

- `docs/agents/discuss/2026-10-26_2231_occ-octomap-perf-measure-g1.md`
- `docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/`
- worktree `/tmp/elfin-occ-octomap-perf-cursor-g1` at `91cd5f082d824f3c6c43eece1a23a3223523ba22`
