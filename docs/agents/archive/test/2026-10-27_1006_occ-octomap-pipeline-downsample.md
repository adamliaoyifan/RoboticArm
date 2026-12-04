# 2026-10-27 -- OctoMap pipeline stages and downsample placement

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-PERF-MEASURE
- revision: 91cd5f082d824f3c6c43eece1a23a3223523ba22

## Summary

Follow-up measurement on the closed PERF-MEASURE campaign: in-domain 30k integrate median is 3233 ms, 78% in `ray_filter_dedup`; the depth cloud has no input voxel grid; 1 cm downsample after optical-Z is occupancy-safe and only helps when many points share a cell (R30 356 ms to 24 ms, A only 2%). No product occupancy or ray change.

## Commands

- `python3 -u /tmp/observer-perf-harness/downsample_probe.py`
- `g++ -O2 -std=c++17 /tmp/unpack_bench.cpp -o /tmp/unpack_bench && /tmp/unpack_bench`

## Evidence

- `docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/PIPELINE_AND_DOWNSAMPLE.md`

## Result

- pass

## Pointers

- `docs/agents/discuss/2026-10-26_2231_occ-octomap-perf-measure-g1.md`
- `docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/downsample_probe/summary.json`
- `docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/BOTTLENECK_REPORT.md`
