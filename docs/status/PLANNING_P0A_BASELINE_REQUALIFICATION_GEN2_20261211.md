# P0-A Baseline Requalification GEN2 — 2026-12-11

**Outcome: BLOCKED; `P0A_base_qualified = False`.** Product source is unchanged. Every scored unit was run once, in the frozen order; no failed gate is waived.

| Gate | Verdict | Evidence |
|---|---|---|
| G0-R | BLOCKED | Closure unchanged=True; product process paths=True; strict all-process terminal coverage=False; protected gate=True |
| G1-R | BLOCKED | C1–C5 pass; 4 C++ cases pass; 2 current-only and 3 non-waivable pytest failures. Extra CTest wrappers failed/timed out and remain preserved. |
| G2-R | PASS | 5/5 PLAN_READY; strict per-unit certification, support, time/SHA and independent collision checks below |

## Five-unit observations

Every paired cell is **GEN2 / GEN1**. These are descriptive observations under different runtime identities, not an A/B speedup result. Nominal durations exclude attach/release waits, sensing and post-place return.

| Unit | Result | Prepare s | First cert s | Winning 8D first s | Peak simultaneous RSS MiB |
|---|---|---|---|---|---|
| inputs03_seed0 | PLAN_READY | 630.121 / 373.552 | 14.046 / 12.345 | 68.951 / 63.415 | 3019.484 / 1408.957 |
| inputs03_seed1 | PLAN_READY | 340.726 / 339.235 | 21.187 / 18.297 | 59.546 / 66.416 | 1322.430 / 1373.961 |
| inputs03_seed2 | PLAN_READY | 366.740 / 405.577 | 16.790 / 11.277 | 63.408 / 80.960 | 1344.305 / 1489.754 |
| A2_seed0 | PLAN_READY | 219.674 / 191.428 | 35.759 / 18.498 | 98.340 / 73.425 | 1150.754 / 1206.902 |
| B2_seed0 | PLAN_READY | 624.919 / 416.847 | 46.758 / 44.510 | 331.711 / 124.599 | 1190.859 / 1306.469 |

| Unit | Nominal six-leg s | Carry s | Max carried tilt deg | Raw min tool-arm mm | Trace MiB |
|---|---|---|---|---|---|
| inputs03_seed0 | 83.270 / 55.606 | 64.084 / 36.400 | 78.915 / 65.532 | 37.142 / 36.121 | 406.898 / 51.479 |
| inputs03_seed1 | 63.069 / 56.309 | 43.882 / 37.496 | 93.453 / 19.979 | 37.142 / 44.961 | 68.279 / 67.921 |
| inputs03_seed2 | 87.981 / 59.043 | 68.795 / 39.837 | 163.877 / 79.030 | 36.739 / 36.121 | 67.227 / 81.499 |
| A2_seed0 | 120.116 / 93.153 | 27.576 / 27.517 | 0.219 / 0.221 | 40.445 / 31.421 | 23.367 / 23.346 |
| B2_seed0 | 116.265 / 124.699 | 51.304 / 47.562 | 148.877 / 104.661 | 2.504 / 2.504 | 21.256 / 29.936 |

RSS is the maximum simultaneous 5 s host/native sample; separate process HWM values remain in each breakdown. Tilt is measured, not constrained; collision certification does not establish suction retention.

| Unit | 6-leg native | Strict ≤10ms | Independent 24-pair clear | Certificate/model SHA | Support gate | Closure error s | Unit PASS |
|---|---|---|---|---|---|---|---|
| inputs03_seed0 | True | True | True | True | True | 0.0 | True |
| inputs03_seed1 | True | True | True | True | True | 0.0 | True |
| inputs03_seed2 | True | True | True | True | True | 0.0 | True |
| A2_seed0 | True | True | True | True | True | 0.0 | True |
| B2_seed0 | True | True | True | True | True | 0.0 | True |

| Unit | Support ratio | Centroid in hull | Zero box overlap |
|---|---|---|---|
| A2_seed0 | 1.000 | True | True |
| B2_seed0 | 1.000 | True | True |

| Unit | Winning score8 | Search terminal | Slots/native/branches |
|---|---|---|---|
| inputs03_seed0 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | NO_REMAINING_LAYER_ALLOWANCE | {'slots': 6, 'native': 56, 'branches': 18} |
| inputs03_seed1 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | BRANCHES_CAP | {'slots': 6, 'native': 28, 'branches': 32} |
| inputs03_seed2 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | BRANCHES_CAP | {'slots': 6, 'native': 33, 'branches': 32} |
| A2_seed0 | [False, 9, True, 0.03649999999999985, 783, 6, 0.9802500000000003, 0.0] | NATIVE_CAP | {'slots': 21, 'native': 64, 'branches': 9} |
| B2_seed0 | [False, 18, False, 0.009999999999999717, 873, 6, 0.7199999999999998, -1.1102230246251565e-16] | WORK_ALLOWANCE_UNAVAILABLE | {'slots': 10, 'native': 20, 'branches': 19} |

## Exclusive timing baseline

Each category partitions the callback wall time. Parent RPC/server ledgers are alternative nested views and must not be added again. Selected leaves are a projection of the same partition. Cells remain GEN2 / GEN1 seconds.

| Exclusive category | inputs03_seed0 | inputs03_seed1 | inputs03_seed2 | A2_seed0 | B2_seed0 |
|---|---|---|---|---|---|
| certification_client | 43.504 / 72.192 | 68.900 / 80.340 | 88.876 / 87.268 | 23.816 / 17.834 | 39.976 / 62.103 |
| connection_client | 82.299 / 170.526 | 130.229 / 111.655 | 128.104 / 151.194 | 34.378 / 25.172 | 511.089 / 263.309 |
| contact_generation | 104.119 / 8.823 | 24.638 / 24.974 | 25.774 / 35.212 | 0.656 / 0.637 | 0.709 / 1.422 |
| ik_client | 3.906 / 5.417 | 6.160 / 4.584 | 3.864 / 5.556 | 4.673 / 4.398 | 10.154 / 5.724 |
| local_phase_client | 22.022 / 21.619 | 17.635 / 18.574 | 19.315 / 20.542 | 44.240 / 40.604 | 6.373 / 9.602 |
| other_profiled_client | 100.683 / 55.468 | 48.210 / 52.558 | 56.039 / 55.311 | 87.752 / 79.472 | 37.938 / 49.112 |
| placement_generation | 160.559 / 21.558 | 23.716 / 24.222 | 23.830 / 25.360 | 13.673 / 13.413 | 7.939 / 14.267 |
| root_setup_and_finalize | 3.009 / 2.578 | 2.565 / 2.869 | 2.504 / 2.597 | 4.655 / 4.553 | 3.367 / 3.357 |
| session_accounting | 51.240 / 7.576 | 9.283 / 9.382 | 8.809 / 11.585 | 2.129 / 1.980 | 5.191 / 4.721 |
| unmeasured_callback | 18.311 / 2.317 | 2.942 / 3.298 | 2.982 / 4.016 | 1.306 / 1.166 | 0.984 / 1.281 |
| unprofiled_inside_search | 40.468 / 5.477 | 6.447 / 6.780 | 6.644 / 6.938 | 2.399 / 2.198 | 1.198 / 1.949 |

| Selected leaf | inputs03_seed0 | inputs03_seed1 | inputs03_seed2 | A2_seed0 | B2_seed0 |
|---|---|---|---|---|---|
| placement_frontier | 89.203 / 16.186 | 18.310 / 18.361 | 18.347 / 18.873 | 11.484 / 11.252 | 6.443 / 12.352 |
| work_key_compute | 47.507 / 25.811 | 21.505 / 23.553 | 26.034 / 24.405 | 44.260 / 40.107 | 14.914 / 21.759 |
| candidate_scenes | 31.130 / 16.035 | 13.725 / 15.269 | 15.879 / 16.434 | 29.165 / 26.132 | 7.948 / 13.643 |
| candidate_intern | 13.458 / 6.100 | 4.670 / 6.375 | 6.575 / 6.479 | 11.291 / 10.466 | 3.382 / 5.600 |
| local_pick | 10.473 / 7.791 | 7.049 / 7.807 | 8.092 / 8.902 | 2.621 / 2.132 | 1.700 / 2.427 |
| local_place | 11.549 / 13.828 | 10.586 / 10.767 | 11.223 / 11.640 | 41.619 / 38.472 | 4.674 / 7.176 |
| aperture_ik | 3.906 / 5.417 | 6.160 / 4.584 | 3.864 / 5.556 | 4.673 / 4.398 | 10.154 / 5.724 |
| connection | 79.746 / 165.518 | 125.287 / 107.286 | 123.243 / 146.067 | 29.110 / 21.134 | 504.904 / 256.409 |
| certification | 43.504 / 72.192 | 68.900 / 80.340 | 88.876 / 87.268 | 23.816 / 17.834 | 39.976 / 62.103 |

## Frozen scope and runtime construction

Product source remains exactly `a93755853b7717cfdee52a8b052cbd41e736c9cf`; the clean tested worktree HEAD is `c20a19b6fc70baa0c27c0760bc45bd53db6c26a0`. No product source was edited. All builds target only `build-p0a-closed`, `install-p0a-closed`, and `log-p0a-closed`. The closure build finished all 10 discovered dependency packages in one successful build. The plan's written list and `colcon list --packages-up-to luggage_planning` both contain 10 packages; its separate “11 packages” wording is a count inconsistency, not an omitted named dependency. All discovered prefixes were checked with both ament_index and `ros2 pkg prefix`.

Each runtime is launched from a sanitized environment and sources only `/opt/ros/humble/setup.bash` then `install-p0a-closed/setup.bash`. ROS `/usr/bin/python3`, CPUs 10/11, domain 224, `PYTHONNOUSERSITE=1`, and explicit hash-verified NumPy 2.2.6 / SciPy 1.15.3 links are retained. No main install, `install-plan-opt`, B0 underlay, or step0 resources overlay is sourced. Atlas stays OFF; no Gazebo/hardware runs are launched.

The installed closure has its complete SHA/mtime ledger. The original install-only freeze is also preserved; auxiliary auditor/loader-instrumentation binary hashes were added before the first live service rehearsal. `closure_after.json` compares the exact frozen set. Each scored unit also checks the installed files before starting. The product source tree and historical protected files have separate before/after ledgers.

The offline replay depends on an operation-parameter helper from `luggage_gazebo`, which is not a dependency of the 10-package build closure. An exact `a9375585` copy of that Python package is retained in `diagnostic_modules`, used only by the diagnostic/test harness; no Gazebo package or simulation is launched. Its file inventory is hash-bound. Archived configuration payloads are extracted byte-identically into GEN2; only their launch/manifest path strings are rewritten, with old/new hashes in `input_path_derivation.json`. Original scene/perception/volume/surface/request and robot-model payloads remain unchanged. This avoids reading the older recapture worktree's mutable configuration locations.

## Test debt and non-waivable failures

The complete installed current suite ran once: **3666 passed, 44 failed, 367 skipped**. Baseline attribution uses the GEN1 method: exact `2e95f31f` Python package copies, selected current failures plus historical failure selectors, in the same closed runtime. The 96 path selectors normalize to 55 unique pytest node IDs; pytest collected/executed those 55, yielding **44 failed and 11 passed**. This is differential attribution, not a second full installed baseline qualification.

Two current-only node failures make G1-R BLOCKED:

- `test_capture_wiring.py::test_actual_fjt_uuid_and_result[cancel]`: observed aborted status 6 / error -4 instead of expected cancellation.
- `test_capture_wiring.py::test_synthetic_production_rate_ros_subscriptions`: non-motion graph deadline exceeded.

Three additional failures are non-waivable because their file was touched by `2e95f31f..a9375585`, even though they reproduce at baseline: `test_contact_recess_collision.py::AcceptanceItemsTest::{test_item2_bottom_sides_and_resting_unchanged,test_item3_carry_and_release_identical_collision,test_item4_masks_not_widened}`. Exact source lines, keyword hits and the touched-file set are in `g1r/nonwaivable_scan.json`. The remaining 39 shared failures are disclosed in the debt ledger; two baseline-only failures now pass. No node was deselected or repaired to change this result.

The four actual C++ CTest cases passed. The command's exclusion expression `^pytest$` did not match the package-prefixed Python wrapper names, so it unintentionally also ran both CTest pytest wrappers: the planning wrapper timed out at 60 s, and the description wrapper failed. The entire invocation is therefore **not** reported green. Those logs/results are preserved, and neither the C++ cases nor the wrappers were rerun. The independently launched complete installed pytest XML is the full current-suite evidence. The unintended wrapper execution overlapped it; that is a recorded harness limitation, not proof of why the two current-only failures occurred and not a waiver of their verdict.

## C1–C5 and independent verification

C1–C5 were rerun against the closed installation. C1 uses the same explicit narrow joint-neighborhood collision fixtures as GEN1; some IK rejections terminate at the check cap with recorded collision evidence rather than proving analytic IK infeasibility. Stationary C2/C3 controls retain GEN1's direct-check setting; all scored units keep direct-check OFF. C3 exercises the four explicit/default bad ACM variants at all seven scene boundaries. C4 gave exactly 9 rejected / 5 passed, and an untouched stale archive is separately refused. C5 checks scoped suction contact and collision against link5/link6/camera/mid360.

The one-time fixed-assembly CAD audit is referenced by hash for unchanged CAD/extrinsics and SRDF; readiness also verifies robot mesh bytes through the closed package resources. S30 numerical evaluation and historical deploy-receipt requalification remain out of scope. No historical SHA receipt is forged.

The standalone auditor CLI is qualified with healthy and colliding cases before judging the new plans. Each winning plan is matched to SHA-256 of its preserved original raw certificate request plus response. All six legs and exact original joint winding are retained. Independent FCL checking covers the 24 required tool-arm pairs and reports raw zero-tolerance minimum distance separately from the unchanged 1 mm policy. The audit-only request copy removes attached cargo solely to isolate this pair inventory; the unmodified native six-leg certificate still checks full world/payload geometry.

A2/B2 require support ratio 1.000 (floating-point equality tolerance 1e-12), centroid inside support hull and zero box overlap. Sampling uses the exact ≤10 ms actual interval bar; the older optional 1 ns roundoff allowance is not used. Nominal trajectory duration and maximum tilt are observations, not execution/retention guarantees. In particular, GEN2 inputs03 seed2 reaches a measured 163.877° carried-box tilt (GEN1: 79.030°), seed1 reaches 93.453°, and B2 reaches 148.877°. These are significant unresolved posture observations; the frozen collision gate contains no tilt constraint, so passing it does not establish acceptable carrying posture or suction retention.

## Process-path and protected-tree evidence

For service sessions, ready/end snapshots bind the prepare host and three native service PIDs through `/proc` maps/environment and Python module files. A loader-only observer records ready/end paths for worker/auditor executables and other spawned processes; Python startup/exit records supplement the explicit group snapshots. The collector passed a real-process healthy/forbidden-environment control. No task code is inserted into the installed product.

`process_path_audit.json` separates complete required-product records from any other task process missing a terminal sample. All 902 retained observations contain zero forbidden main-tree paths. The seed0 grouped end file contains only its Python host; its three native service terminal snapshots are present in the loader records and are joined by the exact manifest PID, with explicit supplemental file references. The original group-only aggregation is preserved as `process_path_audit_group_only.json`; no live process or scored unit was rerun. Ten test/helper processes still lack terminal records (six from the failed CTest invocation and four from the full pytest run), so the strict all-process G0-R gate remains BLOCKED. A killed test/helper without end data is not silently labeled complete. All snapshots, including incomplete ones and the failed CTest invocation, remain available. `verification.json` applies the strict evidence-completeness verdict rather than substituting absence of observed forbidden paths for missing observations.

`task_command_ledger.json` records the isolated build/test/replay commands. Main src/install differences, if any, require explicit non-task Git/build attribution under GEN2; immutable B0, GEN1 install, historical evidence and the tested source tree cannot be waived. Protected files are never restored/touched to conceal a difference. The before/after comparison covers 710,849 entries and finds zero changes, including main src/install, old isolated installations and historical evidence. The task source delta is zero, the closure is unchanged, and the final process cleanup audit finds no remaining task service/runner process. The same unrelated pre-existing main-workspace untracked YAMLs remain outside task scope.

## Limits and next-step boundary

Five ordered once-only units are an AND smoke gate, not a statistical reliability claim. GEN1 comparisons are descriptive: runtime identities differ and IK/planning remain nondeterministic; no speedup claim is made. Not evaluated: trajectory posture constraints, suction retention, P0-B, S30 numerical safety, deploy receipt requalification, hardware/Gazebo, Line 2/3 acceleration, or ten-box sequential completion. No downstream optimization starts on an unqualified baseline.


## Closure identity and evidence

- Product revision: `a93755853b7717cfdee52a8b052cbd41e736c9cf`; tested clean HEAD: `c20a19b6fc70baa0c27c0760bc45bd53db6c26a0`.
- Closure SHA-256: `017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`.
- Evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen2`.
- `manifest.json` binds the report and primary artifacts; each unit manifest binds its raw boundary payload inventory. The lightweight manifest is also committed beside this report in the worktree.
- `closure_freeze.json`, `closure_after.json`, `process_path_audit.json`, `protected_before/after*.json`, `protected_attribution.json`, `task_command_ledger.json`, `process_cleanup_audit.json`, `verification.json` and `failed_attempts.json` preserve the complete gate chain.
- `g1r/test_debt_ledger.json` and `g1r/nonwaivable_scan.json` retain exact failure IDs/causes/source hits. Full XML/logs and failed test temporary capture directories remain in GEN2.
- No product-source edit, historical-evidence overwrite, protected-install rollback, budget relaxation or scored retry was performed.
