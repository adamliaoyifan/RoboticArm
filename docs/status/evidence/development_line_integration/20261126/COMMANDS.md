# Integration commands and attempts

Working tree for all tests: /tmp/elfin-development-integration-20261126, created
from plan 866d7092 and merged with research/uld-curobo-cpu-benchmark-g1.
Final tested source: 378a5027c76154c6b2d2e4d9f7c817c147d41ce8.

Research command (same for all three attempts):
```bash
source /opt/ros/humble/setup.bash
export ELFIN_E2E_ROOT=/home/adamliao/work/elfin_e2e
/tmp/uld-upper-python/bin/python -m unittest discover -s research/uld_upper_layer/tests -v
```
1. Original merged code: 214 executed, 18 errors (retired scene path), 1 failure (missing historical up atlas).
2. After replacing old default with deployment config and restoring exact archived atlas: 296 executed, 5 failures. Actual collision/layout differences demonstrate that substituting the current deployment changes the research fixture. This intermediate approach was replaced, not accepted.
3. After migrating the original geometry into a named research-only reference fixture: 296/296, zero failures/errors/skips. No assertions changed. Geometry equality checked against source YAML after removing only resource-path changes.

Hardware final command:
```bash
source /home/adamliao/.cache/elfin-capacity-certreserve-20261126/install-production/setup.bash
export PYTHONPATH="$PWD/src/luggage_planning:$PWD/src/luggage_description:$PWD/src/luggage_perception:$PWD/src/luggage_packing:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
/usr/bin/python3 -m pytest -v src/luggage_planning/test/test_hardware_pick_dry_run.py src/luggage_planning/test/test_suction_retry_state_machine.py src/luggage_planning/test/test_suction_candidate_planning.py src/luggage_planning/test/test_hardware_pick_launch.py src/luggage_planning/test/test_hardware_prior_retry_binding.py src/luggage_planning/test/test_frame_migration_pick.py src/luggage_planning/test/test_isolated_pick_phases.py --junitxml=<evidence>/hardware_final.xml
```
Red baseline used only test_hardware_pick_dry_run.py before fixes: 10 failed, 1 passed.
Initial post-fix run used first five modules: 105 passed, 4 subtests passed.
Final added authorization-refusal test and expanded related modules: 128 passed,
79 subtests passed, no errors/failures/skips. Red/initial/final logs and XML retained.
Source planning/description/perception/packing packages override installed Python;
ROS IDL and transport dependencies come from the frozen install. This is source
integration validation, not a rebuilt install or hardware certification.

The archived before-driver plus dry_run_motion_comparison.json preserve the
same-input comparison: refused dry-run before => exit3 plus move call; after =>
exit3 and zero calls. No physical robot or simulator was used.
