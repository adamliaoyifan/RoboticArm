#!/usr/bin/env bash
set -euo pipefail
workspace="${1:?isolated worktree}"
evidence="${2:?fresh output directory}"
mkdir "$evidence"
cd "$workspace"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export G_INGRESS_TEST_MODE=installed
# Fixture-only paths are added after run.sh clears inherited overlays.
scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output "$evidence/install.json" > "$evidence/install.log" 2>&1
scripts/production/run.sh bash -c 'export PYTHONPATH="$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PWD/src/luggage_gazebo/test:$PWD/scripts/production:$PYTHONPATH"; exec /usr/bin/python3 -m pytest -q src/luggage_mapping/test/test_entry_coverage.py src/luggage_gazebo/test/test_entry_survey.py src/luggage_gazebo/test/test_entry_view_intent.py src/luggage_gazebo/test/test_operation_entry_survey.py src/luggage_gazebo/test/test_operation_initialization.py src/luggage_gazebo/test/test_startup_observation.py src/luggage_gazebo/test/test_startup_view_inputs.py src/luggage_gazebo/test/test_startup_view_intent.py src/luggage_gazebo/test/test_operation_sim_driver.py scripts/production/test_simulation.py scripts/production/test_observation_snapshots.py scripts/production/test_failure_window.py scripts/production/test_reference_capture_cli.py scripts/production/test_lidar_evidence.py --junitxml="$1/tests.xml"' installed-tests "$evidence" > "$evidence/tests.log" 2>&1
scripts/production/run.sh ros2 run luggage_gazebo joint_operation_sim_driver.py --help > "$evidence/driver_help.txt" 2>&1
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --help > "$evidence/runner_help.txt" 2>&1
