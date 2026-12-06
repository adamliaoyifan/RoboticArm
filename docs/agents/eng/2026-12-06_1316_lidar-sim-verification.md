# 2026-12-06 -- Lidar integration verification round: switches landed, verification in progress

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: open

## Summary

The user approved a plan to verify in simulation what can be verified about lidar integration
(10 Hz map updates, lidar integrating while the arm moves, depth endpoint discretization
equivalence, floor-return margin, then the five-box closed loop). Step V0 is done: two switches
that default to the old behaviour were added (depth update rate limit, lidar stationarity gate),
wired through the launch and profile, covered by tests, and the production install was rebuilt
and checked. Steps V1a, V1b, V2, V3 and V4 have not been run yet.

## Result

- `operation_depth_max_rate_hz` (default `0`): at most one admitted depth frame per rate window
  on the acquisition clock. One frame per window, not a minimum interval since the last frame,
  because a strict 100 ms interval leaves a 15 Hz source at 7.5 Hz. Motion-refused frames do not
  claim a window. The lidar adapter is not rate limited (the sensor already runs at 10 Hz).
- `operation_lidar_require_settled` (default `true`): when false, the stationarity gate is
  skipped; frame, xyz, freshness and stamp-order checks are unchanged.
- Both keys are declared launch arguments, because an undeclared profile key is rejected with
  `UNKNOWN_PROFILE_SETTING`.
- One deviation from the plan text: the plan described the rate limit as a minimum interval
  since the last admitted frame; the implemented rule is one frame per window, for the reason
  above.

## Verification

- `pytest src/luggage_perception/test/test_observer_depth.py src/luggage_perception/test/test_observer_lidar.py -q`
  against the source tree: 17 passed. Against the rebuilt install: 17 passed.
- `pytest src/luggage_gazebo/test/test_operation_launch.py -q` against the source tree: 48 passed.
  Against the rebuilt install: 48 passed.
- `pytest` on `test_startup_probe.py`, `test_semantic_asset_resolution.py`, `test_platform_model.py`,
  `test_sim_livox_bridge.py`, `test_operation_map_selection.py`: 60 passed, 3 skipped.
- `scripts/production/build.sh --evidence docs/status/evidence/five_box_mixed_closed_loop/20261206/build_lidar_01`:
  17 packages, exit 0.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output .../build_lidar_01/install.json`:
  passed, 375 checks.
- V1a, V1b, V2, V3, V4: not run: pending in this round.

## Pointers

- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md` (section 雷达接入验证轮)
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/build_lidar_01/`
- `src/luggage_perception/luggage_perception/observer_depth.py`, `src/luggage_perception/luggage_perception/observer_lidar.py`
- `src/luggage_gazebo/luggage_gazebo/operation_launch.py`, `src/luggage_gazebo/launch/sim_world.launch.py`
