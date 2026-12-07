# 2026-12-07 -- TEST-3B independent verification

- role: test
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: TEST-3B
- revision: 444aea5cec6e87594a723e5acf08e4c2880a1be7

## Summary

Independent Release build and audit of `444aea5` (workspace HEAD `28239a87` does not change `src/luggage_perception`). All six Wave 1 findings are implemented and fail closed. No new Blocker or Major defect. G3-A bars hold: residual p99 0.138271 mm, origin shift 3.1008 mm exact and 2.97677 mm bucket, mean 0.704624 ms, p99 0.712351 ms, background removal 0, robot removal 300/300, payload removal 100/100.

## Commands

- `source scripts/setup/env.sh && rm -rf /tmp/verify_test3b && cmake -S src/luggage_perception -B /tmp/verify_test3b -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && cmake --build /tmp/verify_test3b -j4` (exit 0)
- `/tmp/verify_test3b/test_lidar_frontend` (10/10 passed)
- `ctest --test-dir /tmp/verify_test3b -R test_lidar_frontend --output-on-failure` (1/1 passed)
- `OBSERVER_SELF_MASK_EXECUTABLE=/tmp/verify_test3b/observer_self_mask_node LIDAR_TEST_URDF=/tmp/verify_test3b/lidar_test_robot.urdf PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -o cache_dir=/tmp/pytest_cache -v src/luggage_perception/test/test_lidar_frontend_wire.py src/luggage_perception/test/test_observer_self_mask_native.py src/luggage_perception/test/test_observer_self_mask_tf_wait.py src/luggage_perception/test/test_observer_lidar.py src/luggage_perception/test/test_observer_depth.py` (34/34 passed)

## Evidence

- `docs/status/evidence/lidar_stage3_20261207/test3b/summary.md`

## Result

- pass

## Pointers

- `docs/agents/discuss/2026-12-07_1743_lidar-stage3-test3b-grok-verification.md`
- `docs/agents/reviews/2026-12-07_1743_st3a-pass-st3b-changes-requested.md`
- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `444aea5cec6e87594a723e5acf08e4c2880a1be7`
