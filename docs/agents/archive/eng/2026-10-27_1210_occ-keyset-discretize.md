# 2026-10-27 -- OccupancyGrid KeySet and optional discretize

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`uld_occ_observer` now keeps the OcTree inside `OccupancyGrid`. Per-frame dedup uses `octomap::KeySet`. `discretize_endpoints` defaults off and, when enabled, casts one free ray per endpoint cell while occupied cells still come from every original endpoint. With the flag off, a 30k in-domain frame keeps the same probability-tree hash as the previous `std::set` path; `ray_filter_dedup` P50 fell from 1742 ms to 132 ms and integrate P50 from 2420 ms to 695 ms on 10 scored frames. Default `config/observer.yaml` bytes are unchanged.

## Commands

- `cmake -S /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer -B /tmp/observer-keyset-build -DOBSERVER_WITH_ROS=OFF -DCMAKE_BUILD_TYPE=RelWithDebInfo`
- `/tmp/observer-keyset-build/observer_keyset_checks`
- `/tmp/observer-keyset-build/observer_profile_checks`
- `/tmp/observer-keyset-build/observer_eval_native --gate o1 --seeds 2 --frames 4 --cloud 512`

## Result

- pass

## Pointers

- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/include/uld_occ_observer/occupancy_grid.hpp`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp`
- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/test/test_occupancy_keyset.cpp`
