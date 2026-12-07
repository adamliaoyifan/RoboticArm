# 2026-12-07 -- TEST-3C independent verification

- role: test
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: TEST-3C
- revision: 361d30ecf8098561bbf192d8fbfa3311da3acb32

## Summary

Independent verification of ST-3C commits `9b3fffa0` and `78218cce` at HEAD `361d30ec` passed. Production build and install checks passed, 193 G3-A tests passed against the rebuilt `install/`, the legacy entry-survey replay returned `PASS` with `frontend_mode=legacy_three_cloud`, and the launch-argument audit found no Blocker or Major defect.

## Commands

- `scripts/agent_start.sh --thread 2026-12-07_1815_lidar-stage3-test3c-grok-verification.md --role test --agent cursor --model grok-4.7 --cli cursor`
- `scripts/production/build.sh --evidence docs/status/evidence/five_box_mixed_closed_loop/20261207/build_stage3_01`
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/five_box_mixed_closed_loop/20261207/build_stage3_01/install.json`
- `/usr/bin/python3 src/uld_occ_observer/test/check_hot_path.py build/uld_occ_observer/CMakeFiles/uld_occ_observer_core.dir/src/occupancy_grid.cpp.o`
- `readelf -d install/uld_occ_observer/lib/uld_occ_observer/observer_node`
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 scripts/production/run.sh` pytest `-q --tb=line -o cache_dir=/tmp/pytest_cache` on the eight G3-A files, with the three sibling test directories prepended to `PYTHONPATH` so `test_operation_map_selection.py` can import its helper modules. Packages resolved from `install/`.
- `scripts/production/run.sh python3 scripts/production/lidar_evidence.py --run docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_stage2_01 --consumer entry-survey --output docs/status/evidence/lidar_stage3_20261207/test3c/legacy_replay.json`

## Evidence

- `docs/status/evidence/lidar_stage3_20261207/test3c/summary.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/build_stage3_01/manifest.json`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/build_stage3_01/install.json`
- `docs/status/evidence/lidar_stage3_20261207/test3c/legacy_replay.json`

## Result

- pass

## Pointers

- `docs/agents/discuss/2026-12-07_1815_lidar-stage3-test3c-grok-verification.md`
- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/eng/2026-12-07_1824_lidar-st3c-launch-evidence.md`
- `docs/agents/eng/2026-12-07_1827_lidar-st3c-g2-evidence-fix.md`
