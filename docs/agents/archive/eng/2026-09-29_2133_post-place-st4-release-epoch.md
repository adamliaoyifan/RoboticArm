# 2026-09-29 -- ST-4 release epoch fix

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done
- parent: POST-PLACE-CONFIRM-20260929
- subtask: ST-4
- base_revision: 43364b0e9704f94d1b1978c1375f8f9b17a3bd14
- started_at: 2026-09-29T14:53:46+08:00
- completed_at: 2026-09-29T21:35:25+08:00

## Summary

Root cause was the post-place verifier reading `/luggage/semantic/cargo_points_untracked` after the pickup epoch had only a held-track cargo detection path; the current untracked cloud was empty (`n_cloud_points: 0`), so the verifier failed with `INSUFFICIENT_TOP_POINTS`. The fix adds an explicit release-current-box service that clears only the pickup role before verification, preserving the Gazebo model for observation and finalizing it only after verified commit.

## Requirement

Implement ST-4 live post-place confirmation wiring in `/tmp/elfin_post_place`, investigate the existing failed rehearsal from evidence, fix the measured root cause without lowering confidence thresholds, build the affected ROS packages, run focused verifier/spawner tests, and attempt non-scored rehearsal only if the sim stack is available.

## Changed

- `/tmp/elfin_post_place/src/luggage_msgs/srv/ReleaseCurrentBox.srv`
- `/tmp/elfin_post_place/src/luggage_msgs/CMakeLists.txt`
- `/tmp/elfin_post_place/src/luggage_gazebo/scripts/pickup_box_spawner_node.py`
- `/tmp/elfin_post_place/src/luggage_gazebo/scripts/place_smoke_driver.py`
- `/tmp/elfin_post_place/src/luggage_gazebo/test/test_post_place_confirmation_wiring.py`
- `/tmp/elfin_post_place/src/luggage_gazebo/test/test_spawner_sync_measured.py`

## Verification

- `python3 -m py_compile src/luggage_gazebo/scripts/pickup_box_spawner_node.py src/luggage_gazebo/scripts/place_smoke_driver.py src/luggage_gazebo/scripts/pack_eval_driver.py`: pass.
- `source /opt/ros/humble/setup.bash && source install/luggage_msgs/share/luggage_msgs/local_setup.bash && PYTHONPATH=src/luggage_perception:src/luggage_gazebo:src/luggage_planning:src/luggage_description:$PYTHONPATH PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q src/luggage_gazebo/test/test_post_place_confirmation_wiring.py src/luggage_gazebo/test/test_spawner_sync_measured.py src/luggage_perception/test/test_placed_box_confirmation.py src/luggage_perception/test/test_untracked_cargo_publish.py`: pass, `26 passed in 0.35s`.
- `source /opt/ros/humble/setup.bash && colcon build --packages-select elfin_control elfin_description elfin_moveit_config luggage_description luggage_msgs luggage_perception luggage_planning luggage_packing luggage_gazebo --symlink-install --event-handlers console_direct+`: pass, `9 packages finished`.
- `source /opt/ros/humble/setup.bash && source install/setup.bash && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -q src/luggage_gazebo/test/test_post_place_confirmation_wiring.py src/luggage_gazebo/test/test_spawner_sync_measured.py src/luggage_perception/test/test_placed_box_confirmation.py src/luggage_perception/test/test_untracked_cargo_publish.py`: pass, `26 passed in 0.38s`.
- `source /opt/ros/humble/setup.bash && source install/setup.bash && scripts/post_place_confirmation_run.sh --profile sim --campaign rehearsal_1 --output docs/status/evidence/post_place_confirmation/2026-09-29_st4_release_epoch_rehearsal`: not evaluated; launch failed before trials because GPU hard gate reported NVIDIA driver unavailable.

## Result

- pass at `11812d24bbebd8dc03d69024bd7a3c723c8cf2d7`; simulation campaign remains not evaluated in this environment due GPU launch gate before any scored unit.

## Pointers

- `docs/agents/discuss/2026-09-29_1453_post-place-st4-sim.md`
- `/tmp/elfin_post_place/docs/status/evidence/post_place_confirmation/2026-09-29_st4_release_epoch_rehearsal/`
- `/tmp/elfin_post_place/docs/status/evidence/post_place_confirmation/2026-09-29_rehearsal_1_failed_low_confidence/`
