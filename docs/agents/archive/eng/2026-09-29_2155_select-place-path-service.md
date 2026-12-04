# 2026-09-29 -- SelectPlacePath service execution evidence

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Wired MOTION-OCC selector-on runs through the production `/trajectory_selector/select_place_path` service, fixed the service slot-frame conversion from `ComputePlacement`, honored atlas runtime overrides in the selector node, and forced selector carry segments to execute fail-closed without OMPL fallback.

## Pointers

- `src/luggage_gazebo/scripts/motion_occ_eval_driver.py`
- `src/luggage_planning/scripts/trajectory_selector_node.py`
- `src/luggage_planning/luggage_planning/trajectory_selector.py`
- `src/luggage_planning/test/test_trajectory_selector.py`
- `scripts/motion_occ_place_path_run.sh`
- `src/luggage_planning/test/test_select_place_path_service.py`
- `src/luggage_planning/test/test_trajectory_selector.py`
- `src/luggage_planning/test/test_joint_path_execute.py`
- `src/luggage_planning/test/test_occupancy_place_paths.py`
- `src/luggage_planning/test/test_motion_planner_occupancy_scope.py`

## Verification

- `python3 -m py_compile src/luggage_gazebo/scripts/motion_occ_eval_driver.py`: pass.
- `bash -n scripts/motion_occ_place_path_run.sh`: pass.
- `source /opt/ros/humble/setup.bash && colcon build --packages-select luggage_msgs luggage_planning luggage_gazebo --symlink-install`: pass.
- `source /opt/ros/humble/setup.bash && colcon build --packages-select luggage_planning luggage_gazebo --symlink-install`: pass after selector node and no-fallback fixes.
- `source /opt/ros/humble/setup.bash && source install/setup.bash && python3 -m pytest -q src/luggage_planning/test/test_select_place_path_service.py src/luggage_planning/test/test_trajectory_selector.py src/luggage_planning/test/test_joint_path_execute.py src/luggage_planning/test/test_occupancy_place_paths.py src/luggage_planning/test/test_motion_planner_occupancy_scope.py`: 63 passed.
- `source /opt/ros/humble/setup.bash && source install/setup.bash && python3 -m pytest -q`: collection blocked by existing `harness.interior_scoring_fixtures` import under ROS `launch_testing` collection.
- A1 strict atlas rehearsal `docs/status/evidence/motion_occ/2026-09-30_0000_select_service_a1/`: failed before selector at `ComputePlacement` with `ATLAS_IDENTITY_UNVERIFIED` (`atlas=85e96b56`, live URDF `1f7b7e14`), teardown residual 0.
- A1 atlas-off service rehearsal `docs/status/evidence/motion_occ/2026-09-30_0009_select_service_a1_atlas_off/`: `SelectPlacePath` selected row `909801483cf95348` / selection `25e9e7130dc9ab73`; transit executed that selected id but failed on cartesian excursion and attempted OMPL before the no-fallback fix.
- Final A1 atlas-off startup `docs/status/evidence/motion_occ/2026-09-30_0012_select_service_a1_atlas_off/`: startup graph rejected duplicate `camera_bridge`; no scored case started. Specific orphan bridge/move_group PIDs were terminated and residual check was clean.
