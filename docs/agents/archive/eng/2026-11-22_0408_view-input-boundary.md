# 2026-11-22 -- Startup input refusal before compatibility fallback

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: 05684b29206e5bc03f0700aafd4b930b25e7310f
- started_at: 2026-11-22T04:02:33+08:00
- completed_at: 2026-11-22T04:08:10+08:00

## Summary

Generation9 proved and repaired malformed distortion being mistaken for an unsupported optional optical model. The actual driver boundary previously issued one IK/action request for each NaN/+Inf/-Inf input; all three now refuse before requests. Finite unsupported distortion retains the guarded baseline. This is scoped offline engineering, not a historical root-cause claim or live acceptance.

## Requirement

- Implement only after a preserved behavioral counterexample; retain existing valid input behavior, one native IK, guarded motion, shared deadline, occupancy/safety semantics and all prior evidence. Original eight-hour deadline remains 2026-11-22T07:55:05+08:00.

## Changed

- `src/luggage_gazebo/luggage_gazebo/startup_view_inputs.py`: check finite distortion before optional-model fallback.
- `src/luggage_gazebo/test/test_startup_view_inputs.py` and `test_startup_view_intent.py`: named refusal, healthy pinhole and finite unsupported driver controls.
- `src/luggage_gazebo/README.md` and `.agents/skills/elfin-regression-closure/SKILL.md`: corrupt inputs must not become compatibility fallback.
- Current engineering index records the result without editing sealed ancestors or old verdicts.

## Verification

- `python3 docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/run_command.py --name before_camera_boundary ...`: expected exit1, three behavioral failures retained; after_camera_boundary exit0,9 passed. Exact argv and source copies are in commands/*/result.json and program_objects.
- Source and installed `scripts/production/run.sh /usr/bin/env PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m pytest -q -o ...` with `test_paths.json`: each174 passed, same174 distinct tests. Installed adds G_INGRESS_TEST_MODE=installed and only test directories to pythonpath.
- `scripts/production/build.sh --evidence docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/build`:15 packages,exit0,no concurrent changes.
- `scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/install_check.json`:291/291 pass.
- Installed archived_fixture exactly once:0.542173s,9.457827s remaining; target/hint/full predicted detail unchanged from generation8;no new native service or action.
- `finalize_boundary.py`: second audit pass; first JSON-progress parser error and its program preserved. No underlying case rerun.
- `verify_ancestors.py`:8 sealed predecessors verified read-only. New evidence seal77 files/7924344bytes excluding manifest self-identities.

## Result

- Scoped pass at product7a69f281b99a4ae47161279b6995948ad18b57eb; evidence44b155b416150626329280773f791b139e5e7967. Thread closed via agent_complete.sh. No live/Gazebo/scored runs.
- Full goal remains active: independent near-floor physical classification is missing, actual observation gain and full-cycle/original3/mixed capacity are unverified. No occupancy clearing, margin/support/gap reduction or privileged simulator inputs.

## Pointers

- `docs/plans/PACKING_VIEW_INPUT_BOUNDARY_20261122.md`
- `docs/agents/discuss/2026-11-22_0402_view-input-g9.md`
- `docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/summary.json`
- `docs/status/evidence/packing_admission_repair/20261122/ENGINEERING_STATUS.md`
