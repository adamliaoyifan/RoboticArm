# 2026-10-27 -- KeySet closeout and frozen retest

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

OccupancyGrid KeySet landed at `c5e9d5b968f84490a49877581a1e682c867aa26f`. Correctness regression passed, including Off diagnostics staying uncollected, portable tests, and a ROS service check that discretize true and false reach the node. The frozen Release Off retest against `91cd5f08` kept matching probability trees and cut integrate time, but every candidate window still missed the original O5 integrate gate. Product acceptance stays not pass.

## Commands

- `cmake -S /tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer -B /tmp/observer-frozen-release -DOBSERVER_WITH_ROS=OFF -DCMAKE_BUILD_TYPE=Release && cmake --build /tmp/observer-frozen-release -j8 && ctest --output-on-failure`
- `python3 docs/status/evidence/occ_owner_b1/occ_keyset_closeout_20261027/harness/test_gate.py`
- `python3 docs/status/evidence/occ_owner_b1/occ_keyset_closeout_20261027/harness/campaign.py`

## Result

- pass for the closeout procedure; diagnostic O5 numbers fail; product acceptance not pass

## Pointers

- `docs/status/evidence/occ_owner_b1/occ_keyset_closeout_20261027/CLOSEOUT_REPORT.md`
- `c5e9d5b968f84490a49877581a1e682c867aa26f`
