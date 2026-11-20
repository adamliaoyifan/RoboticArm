# G4 evidence-backed repair result

Product commit: a7aeff1d. Scope: execution failure capture and explicit observed-map qualification. Historical g4 FAIL remains; no live simulation/native experiment or scored case was run by this repair.

## Changes

- Driver stage accepts an explicit returned-result classifier. Execute payload refusal and invalid success (nonterminal/possibly held cargo) are journaled as refused before cycle-level handling; no early exception prevents authorized pre-pick recovery.
- Collector audits the actual semantic refusal. A completed campaign without a failure hold can retain recovered refusal attempts without demanding a terminal failure window. Success plus a failure hold remains audited.
- Added explicit --map-initialization observed-only for observer backend. Uses only existing requested views, never declares or resets map, rejects declaration provenance/epoch drift, and requires coherent observed evidence before prepare. It is an opt-in qualification path; default declared-empty remains. A valid observed map does not certify placement coverage or a feasible route.
- Exact archived model identity already matched. Audit disproved missing-string explanation for unexecuted P1. No speculative launch patch made. Earlier replay shell newline mutation is documented; preserved final YAML/native response match archive.

## Verification

- Source-focused tests:96 passed (combined02.log); included actual stage -> collector -> official audit CLI with action payload failure, plus recovery and map qualification controls.
- Production build:15 packages, exit0,10.734s, concurrent_changes=[] (build01/manifest.json).
- Install:283/283 passed (install01.json).
- Production-installed affected tests:103 passed (installed_tests.log). Covers failure-window CLI healthy/negative controls, driver/cycle recovery, initialization, capture wiring/budgets and observer capture.
- Initial environment attempts preserved: failure_window_tests.log had17 pass/2 fail because default Python lacked ROS; failure_window_ros_tests.log failed unrelated plugin collection. Correct production environment, explicit helper paths and disabled external pytest auto-plugins yielded above passing results; no product workaround for environment failures.
- Contract check passed. Global whitespace check retains unrelated pre-existing blank EOF lines in docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md:78 and docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md:87. Product/document scoped check passed. Archived raw build/failed-test logs retain original trailing whitespace; evidence-inclusive diff check reports those verbatim lines.

## Reproduce

Build: scripts/production/build.sh --evidence NEW_DIRECTORY
Install: scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output NEW_JSON
Tests: scripts/production/run.sh bash -c 'export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; export PYTHONPATH="$PWD/scripts/production:$PWD/src/luggage_gazebo/test:$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PYTHONPATH"; /usr/bin/python3 -m pytest -q scripts/production/test_failure_window.py src/luggage_gazebo/test/test_operation_sim_driver.py src/luggage_gazebo/test/test_operation_pickup_recovery.py src/luggage_gazebo/test/test_operation_initialization.py src/luggage_gazebo/test/test_operation_capture_wiring.py src/luggage_gazebo/test/test_operation_capture_budget.py src/luggage_gazebo/test/test_observer_failure_capture.py --disable-warnings --tb=short'
Identity: scripts/production/run.sh /usr/bin/python3 docs/status/evidence/retreat_feasibility/20261120/codex_identity_audit/audit.py

## Remaining work and claim limits

Observed-only full Prepare positive qualification and pre-decision observation coverage are not_evaluated; opt-in safety checks do not solve blind corridors. Exact model bytes no longer justify skipping the producer replay. Initial view feasibility and coverage must be measured before changing production default or adding motion. Existing unknown/occupied constraints remain. No density/capacity/reliability/performance gains claimed. Failure-window old archives remain incomplete and are not rescored.
