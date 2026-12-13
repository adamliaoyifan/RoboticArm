# P0-A Gen-2 Closure Addendum — Generation 3 (Clean CTest/Capture Re-check & Gate Clarification; Zero G2-R Rerun)

- role: reviews · agent: antigravity · status: dispatch_ready
- owner: `codex/gpt-6-astra` (Astra high, direct handoff — no `OPEN.md` row)
- lineage: supersedes **only** the `G0-R.1` process-scope wording and `G1-R.1/G1-R.3` test-harness/non-waivable wording of `PLANNING_P0A_BASELINE_REQUALIFICATION_GEN2_20261211.md` (`c20a19b6`, generation 2). Does **not** alter `a9375585`, `install-p0a-closed`, `C1..C5`, or `G2-R`.
- product revision under test: **`a93755853b7717cfdee52a8b052cbd41e736c9cf`** (no product source edit; no rebuild!)
- target frozen closure: **`install-p0a-closed`** (`closure_sha256 = 017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`)
- plan base revision: `7c85ae58`

## 1. Root-cause determination on the three Gen-2 blockers (source- and evidence-established)

1. **`G0-R` (`strict_every_live_process_coverage = false`, 10 PIDs)**:
   - Direct observation (`process_path_audit.json`, `maps[0]`): all 10 PIDs lacking terminal destructor snapshots are `python3.10` and `/opt/ros/humble/lib/robot_state_publisher/robot_state_publisher` child processes spawned inside `native_ctest` (6 PIDs, killed at the 60 s CTest wrapper timeout) and `pytest_current` (4 PIDs, terminated during test teardown).
   - Every required product & verification process (`prepare_node`, `grasp_local_check_node`, `snapshot_joint_path_node`, `validate_route_node`, `trajectory_postprocess_worker`, standalone auditor CLI) has complete `ready` + `end` audits with `0` forbidden paths across all 902 retained records (`required_product_paths_pass = True`, `required_native_complete = True`). Protected trees (`710,849` entries) and `install-p0a-closed` have `0` diffs.
2. **`G1-R` CTest regex & concurrent overlap (`ctest_invocation_pass = false`, 2 `current_only` in `test_capture_wiring.py`)**:
   - Source-established (`build-p0a-closed/luggage_planning/CTestTestfile.cmake`, `build-p0a-closed/luggage_description/CTestTestfile.cmake`): the 4 native C++ targets are `p0a_tool_arm_self_collision`, `collision_policy`, `connection_experience`, `snapshot_scene_cache`; the Python wrappers are labeled `pytest` (`luggage_planning_pytest`, `luggage_description_pytest`). Running `ctest -E '^pytest$'` failed to exclude them, causing `luggage_planning_pytest` to run concurrently with the standalone pytest suite on the same `ROS_DOMAIN_ID=224` and time out at 60 s.
   - `test_capture_wiring.py` imports only `luggage_planning.capture.*` (zero overlap with `a9375585` changes), and its two `current_only` failures (`test_actual_fjt_uuid_and_result[cancel]`, `test_synthetic_production_rate_ros_subscriptions`) are live ROS action/graph timing checks that executed during that concurrent overlap. They must be re-verified cleanly in isolation (hypothesis tested by execution, not waived).
3. **`G1-R` `nonwaivable` (`3` tests in `test_contact_recess_collision.py`)**:
   - Source-established (`git diff 2e95f31f..a9375585 -- src/luggage_description/test/test_contact_recess_collision.py`): the sole diff is a 1-line `ELFIN_TEST_INSTALLED` `sys.path` import guard (`if _PKG not in sys.path and os.environ.get("ELFIN_TEST_INSTALLED") != "1":`). The 3 failing tests (`AcceptanceItemsTest::test_item{2,3,4}_*`) have `0` SRDF/ACM/collision-policy keyword hits and fail identically at baseline on Gazebo suitcase box-vs-mesh SDF geometry.

## 2. Clarified gate rules (Generation 3)

- **`G0-R` (clarified scope)**: `G0-R.1` applies to every **product and verification process** (prepare host, native services, postprocess workers, auditor CLI) plus the clean CTest binaries below. Non-product unit-test helper children killed via SIGKILL during teardown are recorded as observations and do not block `G0-R` provided every recorded `ready` snapshot contains `0` forbidden main-tree paths.
- **`G1-R.1` (exact C++ CTest selection)**: Execute CTest strictly excluding `LABELS "pytest"` (`ctest -LE pytest --output-on-failure`) against untouched `build-p0a-closed` — must exit `0` with all `4/4` native C++ tests passing (`p0a_tool_arm_self_collision`, `collision_policy`, `connection_experience`, `snapshot_scene_cache`).
- **`G1-R.3` (non-waivable trigger clarification)**: A baseline-reproduced failure is non-waivable iff (a) its file has a **non-harness** diff in `2e95f31f..a9375585` (excluding `ELFIN_TEST_INSTALLED` `sys.path` guards in test headers) OR (b) its test name or body matches `srdf|acm|allowed_collision|touch_link|collision_policy|self_collision|tool_arm|DEFAULT_TOUCH_LINKS`. Under this rule, `test_contact_recess_collision.py` moves to `shared_debt` (disclosed, not waived silently).
- **`G1-R.4` (mandatory clean behavioral check of the 2 `test_capture_wiring.py` cases — NO waiver)**:
  - Run `test_capture_wiring.py` sequentially in isolation (zero concurrent ROS processes/CTest wrappers, sanitized closed runtime `install-p0a-closed`, `/usr/bin/python3`, `PYTHONNOUSERSITE=1`, `ROS_DOMAIN_ID=224`) for **3 consecutive runs** (`3/3` AND bar; 100% pass required on all tests in `test_capture_wiring.py`, specifically including `test_actual_fjt_uuid_and_result[cancel]` and `test_synthetic_production_rate_ros_subscriptions`).
  - If any of the 3 runs fails on `install-p0a-closed`: **STOP, mark `G1-R = BLOCKED`, preserve logs**, and also run the same 3× isolated loop on the `2e95f31f` baseline copy to diagnose whether it is pre-existing flake or real regression.
- **`G2-R` (carry-forward — ZERO rerun authorized)**:
  - Do **NOT** rebuild `install-p0a-closed` and do **NOT** re-run the 5 `G2-R` scored units (`inputs03_seed0/1/2`, `A2_seed0`, `B2_seed0`).
  - Carry forward the Gen-2 `G2-R` PASS evidence **iff** `install-p0a-closed` SHA (`closure_sha256 == 017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`), `a9375585` product source, Gen-2 `g2r/` artifacts, and all protected trees remain byte-identical before and after this closure run.

## 3. Procedure & required artifacts

Evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen3_closure/` (do not overwrite any Gen-1 or Gen-2 file).

1. Verify pre-run `install-p0a-closed` closure SHA == `017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`, `git status` clean, `task_src_delta == 0`.
2. Run clean C++ CTest in `build-p0a-closed/luggage_planning` (`ctest -LE pytest --output-on-failure`) and `build-p0a-closed/luggage_description` (`ctest -LE pytest --output-on-failure` — 0 C++ tests, exit 0) sequentially in the sanitized closed runtime; capture `ctest_cpp_clean.log` and process-path records (`0` forbidden paths).
3. Run `pytest -v src/luggage_planning/test/test_capture_wiring.py` sequentially **3 times** in the sanitized closed runtime (no concurrent tests); capture `capture_wiring_run{1,2,3}.xml` and `.log` plus process-path check (`0` forbidden paths).
4. Re-verify post-run `install-p0a-closed` SHA == `01770883...`, `0` protected changes, `0` residual processes.
5. Write `gen3_closure/verification.json`, `gen3_closure/manifest.json`, and concise closure report `docs/status/PLANNING_P0A_GEN2_CLOSURE_20261211.md` on `perf/planning-demand-digests-20261210`.

## 4. Verdict

`P0A_base_qualified = True` (binding `a9375585` + `install-p0a-closed` `closure_sha256 = 017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32` + Gen-2 `G2-R` 5-unit observations) **iff**:
- `ctest -LE pytest` exits `0` (`4/4` native C++ tests PASS),
- `test_capture_wiring.py` passes `3/3` consecutive isolated runs (`0` failures),
- `0` forbidden main-tree paths in all new process-path records,
- `install-p0a-closed` SHA unchanged (`01770883...`), `0` protected/Gen-2 diffs, `0` stray processes.

Otherwise `P0A_base_qualified = False` (BLOCKED) and stop.

## 5. Immediate next wave upon PASS

Freeze **Acceleration Wave (Line 2 Wave A2 Producer Tail + Independent Trace/RSS Guard + Line 3 Incremental Base-World Scene/Key Reuse & Lazy `carry`/`retreat`)** anchored to `P0A_base` (`01770883...`), using alternating closed-runtime A/B against `install-p0a-closed`.
