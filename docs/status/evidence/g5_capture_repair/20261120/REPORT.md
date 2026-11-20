# G5 terminal capture repair

Product commit: `9d82b2280e71ebe6179d25e02c78bf55400b77cc`.

Observed historical g5: driver manifest goes directly from refused qualify_initial_observation to failure snapshots, with no failure_stationary_capture. Five bag topics end 0.351–0.410 simulated seconds after failure. Their prehistory is 8.26–8.307 seconds, shorter than the required 10 seconds. Source mechanism: outer exception branch selected only named errors, multi-box workloads, or capture-operation execute errors. Single-box NO_OBSERVED_MAP bypassed trigger/hold. The prehistory deficiency is independent and cannot be repaired retroactively.

Changed the terminal driver boundary to trigger/hold/close any allocated failure collector. Existing 25 wall-second hold, safety behavior, observation actions, map policy and audit thresholds are unchanged. Recoverable refusals remain inside the cycle. The focused regression follows the real observed-only qualification path, confirms refusal before prepare/execute, terminal evidence retention and unchanged INCOMPLETE result. Other finite controls cover native/controller/preparation refusal, successful cycles, recovered attempts and collector absence.

Verification:
- tests01.log: 105 passed before the added real-qualification-path test.
- tests02.log: all 56 driver tests passed with that additional case.
- build01/manifest.json: 15 packages, exit 0, 10.358 seconds, no concurrent changes.
- install01.json: 283 checks passed.
- installed_tests.log: final 106 tests passed, 0 failed/errors/skipped, with G_INGRESS_TEST_MODE=installed.
- No live run. This does not establish usable observed coverage or fix all window-content limitations. Original3 remains not_evaluated; g4/g5 results unchanged.

## Exact independent verification commands

Run from the repository root. Write logs to a NEW evaluator-owned directory, never these engineering logs.

```bash
sha256sum --check --quiet docs/status/evidence/g5_capture_repair/20261120/diagnostic_inputs.sha256
scripts/production/run.sh bash -c 'export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 G_INGRESS_TEST_MODE=installed; export PYTHONPATH="$PWD/scripts/production:$PWD/src/luggage_gazebo/test:$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PYTHONPATH"; /usr/bin/python3 -m pytest -q scripts/production/test_failure_window.py src/luggage_gazebo/test/test_operation_sim_driver.py src/luggage_gazebo/test/test_operation_pickup_recovery.py src/luggage_gazebo/test/test_operation_initialization.py src/luggage_gazebo/test/test_operation_capture_wiring.py src/luggage_gazebo/test/test_operation_capture_budget.py src/luggage_gazebo/test/test_observer_failure_capture.py --disable-warnings --tb=short'
scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output docs/status/evidence/g5_capture_repair/20261120/claude_diag/install.json
```

Require both before/after hash checks exit 0 over 7560 files; 106 tests and 283 install checks pass. The identity set rehashes the previous frozen production keyset against this repair and adds g5 archived coverage1 inputs. This is a NEW offline diagnostic identity, not authorization to reuse historical live results. Bind archived behavior to archived source/launch identity separately. Dirty baseline is preserved; do not commit or repair unrelated changes. Any protected-byte mismatch blocks current-code verification; report the path, do not refresh expected hashes.

## Prevention and residuals

Error-name/workload filtering caused terminal evidence omission. One outer-boundary rule and the qualification regression prevent that class without maintaining another list of error names. The hold remains wall-clock bounded; it cannot promise five simulated seconds under arbitrary real-time factor. The pre-window cannot predate simulation start. Claude must diagnose capture readiness and observation integration from existing data before recommending another live attempt; no extra viewpoint, hull inset, sensor clearing or retry is authorized by this repair.
