# P0-A Tool↔Arm Self-Collision Repair and Safety Baseline — 2026-12-11

**Outcome: BLOCKED — repair implemented; `P0A_base` is not qualified.** G0 observes concurrent main-workspace/install changes; full G1 has 41 baseline-reproduced test failures. The complete five-unit authorized G2 observation is retained below; no failed gate is waived.

| Gate | Verdict | Evidence |
|---|---|---|
| G0-P0A | BLOCKED | 418 protected-tree differences from concurrent main commits/build; see attribution. Isolated native hashes and teardown separately checked |
| G1-P0A | BLOCKED | 4/4 native ctest; C1..C5 pass; installed pytest 3669 pass / 41 fail / 367 skip |
| G2-P0A | PASS | 5/5 PLAN_READY; see per-unit exact safety/sampling verdicts |

## Five-unit replanning results

| Unit | Result | Prepare s | First cert s | Winning 8D first s | Nominal six-leg s | Carry s | Peak RSS MiB |
|---|---|---|---|---|---|---|---|
| inputs03_seed0 | PLAN_READY | 373.552 | 12.345 | 63.415 | 55.606 | 36.400 | 1408.957 |
| inputs03_seed1 | PLAN_READY | 339.235 | 18.297 | 66.416 | 56.309 | 37.496 | 1373.961 |
| inputs03_seed2 | PLAN_READY | 405.577 | 11.277 | 80.960 | 59.043 | 39.837 | 1489.754 |
| A2_seed0 | PLAN_READY | 191.428 | 18.498 | 73.425 | 93.153 | 27.517 | 1206.902 |
| B2_seed0 | PLAN_READY | 416.847 | 44.510 | 124.599 | 124.699 | 47.562 | 1306.469 |

The B2 carried-box maximum tilt is **104.661°** (inputs03 seed2: **79.030°**). These are geometric baseline observations, not evidence of suction retention or acceptable execution posture. P0-A leaves the trajectory-shape/retention problem unresolved.

RSS is the maximum **simultaneously sampled** host + native resident total, with 5 s sample period; separate per-process HWM values remain in each breakdown. Nominal trajectory durations exclude sensing, attach/release waits and post-place return, and are not measured execution durations.

| Unit | Six-leg native | Independent tool-arm clear (>1 mm policy) | Raw minimum mm | Max carried tilt deg | Largest sample gap ns | Strict ≤10ms | G2 unit |
|---|---|---|---|---|---|---|---|
| inputs03_seed0 | True | True | 36.121 | 65.532 | 9998120.666666746 | True | PASS |
| inputs03_seed1 | True | True | 44.961 | 19.979 | 9997693.151073456 | True | PASS |
| inputs03_seed2 | True | True | 36.121 | 79.030 | 9999091.05015564 | True | PASS |
| A2_seed0 | True | True | 31.421 | 0.221 | 9999038.211868286 | True | PASS |
| B2_seed0 | True | True | 2.504 | 104.661 | 9999438.631515503 | True | PASS |

Any raw negative distance within the unchanged 1 mm numerical tolerance is reported rather than rounded to collision-free. The actual sample-gap check is separate from the native request limit and applies the frozen exact ≤10 ms bar.

| Unit | Support ratio | Centroid in support hull | Zero box overlap |
|---|---|---|---|
| A2_seed0 | 1.000 | True | True |
| B2_seed0 | 1.000 | True | True |

## Timing, memory and layout baseline

Exclusive categories below partition the callback wall time. They must not be added to the alternative native RPC/server nesting ledger. Full named intervals, accounting and stage boundaries are retained in each `breakdown.json`; closure must be ≤1e-6 s.

| Exclusive category (s) | inputs03_seed0 | inputs03_seed1 | inputs03_seed2 | A2_seed0 | B2_seed0 |
|---|---|---|---|---|---|
| certification_client | 72.192 | 80.340 | 87.268 | 17.834 | 62.103 |
| connection_client | 170.526 | 111.655 | 151.194 | 25.172 | 263.309 |
| contact_generation | 8.823 | 24.974 | 35.212 | 0.637 | 1.422 |
| ik_client | 5.417 | 4.584 | 5.556 | 4.398 | 5.724 |
| local_phase_client | 21.619 | 18.574 | 20.542 | 40.604 | 9.602 |
| other_profiled_client | 55.468 | 52.558 | 55.311 | 79.472 | 49.112 |
| placement_generation | 21.558 | 24.222 | 25.360 | 13.413 | 14.267 |
| root_setup_and_finalize | 2.578 | 2.869 | 2.597 | 4.553 | 3.357 |
| session_accounting | 7.576 | 9.382 | 11.585 | 1.980 | 4.721 |
| unmeasured_callback | 2.317 | 3.298 | 4.016 | 1.166 | 1.281 |
| unprofiled_inside_search | 5.477 | 6.780 | 6.938 | 2.198 | 1.949 |

| Selected exclusive leaf (s) | inputs03_seed0 | inputs03_seed1 | inputs03_seed2 | A2_seed0 | B2_seed0 |
|---|---|---|---|---|---|
| placement_frontier | 16.186 | 18.361 | 18.873 | 11.252 | 12.352 |
| work_key_compute | 25.811 | 23.553 | 24.405 | 40.107 | 21.759 |
| candidate_scenes | 16.035 | 15.269 | 16.434 | 26.132 | 13.643 |
| candidate_intern | 6.100 | 6.375 | 6.479 | 10.466 | 5.600 |
| local_pick | 7.791 | 7.807 | 8.902 | 2.132 | 2.427 |
| local_place | 13.828 | 10.767 | 11.640 | 38.472 | 7.176 |
| aperture_ik | 5.417 | 4.584 | 5.556 | 4.398 | 5.724 |
| connection | 165.518 | 107.286 | 146.067 | 21.134 | 256.409 |
| certification | 72.192 | 80.340 | 87.268 | 17.834 | 62.103 |

The selected-leaf table is a projection of the preceding partition, not another additive cost total. No speedup or latency improvement is inferred; P0-A establishes observations under the corrected safety model.

| Unit | Winning score8 | Trace MiB | Raw response MiB | Closure error s |
|---|---|---|---|---|
| inputs03_seed0 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | 51.479 | 51.521 | 0.0 |
| inputs03_seed1 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | 67.921 | 67.963 | 0.0 |
| inputs03_seed2 | [False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16] | 81.499 | 81.541 | 0.0 |
| A2_seed0 | [False, 9, True, 0.03649999999999985, 783, 6, 0.9802500000000003, 0.0] | 23.346 | 23.392 | 0.0 |
| B2_seed0 | [False, 18, False, 0.009999999999999717, 873, 6, 0.7199999999999998, -1.1102230246251565e-16] | 29.936 | 29.980 | 0.0 |

| Unit | Search terminal | Slots/native/branches used |
|---|---|---|
| inputs03_seed0 | BRANCHES_CAP | {'slots': 6, 'native': 31, 'branches': 32} |
| inputs03_seed1 | BRANCHES_CAP | {'slots': 6, 'native': 30, 'branches': 32} |
| inputs03_seed2 | BRANCHES_CAP | {'slots': 6, 'native': 34, 'branches': 32} |
| A2_seed0 | NATIVE_CAP | {'slots': 21, 'native': 64, 'branches': 8} |
| B2_seed0 | DECLARED_STREAMS_EXHAUSTED | {'slots': 11, 'native': 35, 'branches': 25} |

## Scope, revision and runtime

Executed the frozen P0-A plan in `/tmp/elfin-planning-demand-v2`, branch `perf/planning-demand-digests-20261210`. User-pinned base `2e95f31f687189a8c7c180fea3fdd399e15643e5` supersedes the older base printed in the plan header. Product implementation/scored revision: `a93755853b7717cfdee52a8b052cbd41e736c9cf`; all five product units started with `dirty == false` and the same frozen native SHA-256 values. A subsequent documentation-only commit records these results.

This task built only `luggage_description` and `luggage_planning`, using the authorized `build-plan-opt` / `install-plan-opt` / `log-plan-opt` paths, `BUILD_TESTING=ON`, Release. Runtime sources main install then the isolated overlay; both package prefixes resolve to `install-plan-opt`. ROS interpreter `/usr/bin/python3`, affinity 10/11, domain 224, `PYTHONNOUSERSITE=1`, Atlas OFF. Original archived 2.01 m geometry is retained. No Gazebo or hardware run; no production defaults, search budgets or quotas changed.

The archived inputs03 sample digest requires NumPy 2.2.6 / SciPy 1.15.3. These are explicitly pinned through campaign-local dependency links, with automatic user-site loading still disabled. `scientific_runtime.json` records versions, paths and hashes; readiness02 verifies original policy/domain/sample identities. This is environment provenance, not a claim that the default system scientific stack reconstructs those archived hashes.

## Repair and boundary behavior

- Both S20/S30 SRDFs remove exactly 20 blanket tool×link1..5 exemptions. Tool×base remains checked; original arm-only pairs remain unchanged.
- Python owns the four-tool/six-arm canonical lists; CMake generates the C++ list header. Both policies reject forbidden explicit/default ACM permissions. Native CONDITIONAL 1 mm numerical contact handling remains unchanged.
- All seven required scene boundaries enforce the policy; target geometry intake and MoveIt state validity intake also validate. Live planning/certification/postprocessing never silently repair input ACMs.
- The offline helper deep-copies and explicitly derives a corrected ACM. G2 records new scene/request/model identities and provenance. Archived URDF/SRDF robot-name metadata is normalized in the derived copy, and `expected_model_sha256` is renewed and checked against the actual installed prepare node before any search.
- Legacy touch links now contain only `suction_panel` and `suction_contact_frame`. Carried cargo versus arm/camera/lidar stays checked. The normative collision policy is updated in the implementation commit.

## G1 behavior controls and test debt

C1 rejects four known tool/link3 collision states across all five native consumers. These are geometric positive controls with an explicit ±0.0001 rad joint neighborhood to prevent IK escaping to another safe branch; G2 uses the original unconstrained model. Some IK controls finish at the check cap with recorded collision evidence, not an analytical infeasibility proof. The worker's initial resolution-ratio fixture failure is preserved; only its non-scored fixture step was refined before the passing replay.

C2 accepts the healthy state through all five native consumers. Stationary boundary controls use direct-check to avoid the separately preserved EIT* identical-endpoint process failure; G2 keeps the required direct-check OFF. C3 rejects panel/link3, mid360/link5, panel/base explicit exemptions and a default-True exemption at all seven boundaries, with `TOOL_ARM_ACM_EXEMPTION_FORBIDDEN`. Unit controls additionally enumerate all 24 pairs, asymmetric wire input, defaults, independent copies and native CONDITIONAL behavior.

C4 reproduces the exact historical verdict: reject A2/A3/A4/A5/A7/A8/B2/B4/B5, pass A1/A6/B1/B3/B6. An unmodified stale archive is separately refused fail-closed. C5 permits intended suction contact and rejects carried payload collision against link5/link6/camera/mid360. All actual native request/response bytes and hashes are preserved.

Native ctest: **4/4 pass**. Final full installed pytest: **3669 passed, 41 failed, 367 skipped**. Thus full G1 is **BLOCKED**, despite C1..C5 passing. Every remaining failure is reproduced against the exact baseline Python package source copied from `2e95f31f`; that comparison attributes test debt and is not an installed-baseline qualification. The failures span old frame/graph inventories, missing fixture/CAD assets, installed-path assumptions and pre-existing slot/model expectations. Detailed node IDs are in `g1_controls/test_failure_attribution.json`; no unrelated behavior or historical SHA receipt was changed to make the suite green. Full ctest wrappers also report pytest failure; the later focused vacuum fixture repair is recorded in `focused02.xml` and final `pytest07.xml`.

## Fixed-assembly audit and invalidated receipts

S20: all 14 retained fixed pairs are covered by fixed-joint topology checks. Ten pairs have measurable collision bodies; four pairs with `elfin_end_link` have no collision body and explicitly report null distance. The detailed raw signed distances/contact depths are in `assembly_geometry_audit.json` and `assembly/S20_geometry.json`. Camera/adapter CAD overlap is about 18.94 mm, adapter/panel about 18.57 mm, adapter/mid360 about 1.335 mm, link6/panel about 0.192 mm. These are fixed-assembly CAD contacts, not physical fit metrology, and do not justify any movable tool-arm exemption. Re-audit after CAD/extrinsic changes.

S30 shared tool mount topology and SRDF XML are checked. Full numerical geometry scan and base link6→end topology are `not_evaluated`: the installed S30 base xacro asset is missing. Its failed expansion is preserved, as permitted by the frozen plan; no S30 numerical safety claim is made.

S20 SRDF SHA changes from `3cfac36d96bc9c815b0d2b9b9cdd321719198541e8a7f25343a439863506936d` to `658cc12cb254fb861a57989ca9731453021d4013a7dbcc0230a65d45aac309cc`. `deploy_asset_manifest.yaml` and both pinned `robot_poses.*.yaml` receipts remain byte-identical to baseline and are intentionally invalid until explicit requalification. Atlas remains OFF.

## Evidence and interpretation limits

Each winning plan is matched to its certificate by **SHA-256 of the original raw request + raw response**, without reserializing either for that hash. Independent FCL auditing uses exact original raw joint/time samples and all 24 tool-arm pairs. Its explicitly recorded audit-only scene copy removes attached cargo to isolate these 24 pairs; the original six-leg native certificate still checks the complete world/payload geometry. Healthy and colliding cases qualify the auditor's real CLI before its campaign verdicts are used. Raw zero-tolerance signed distances are reported separately from the unchanged >1 mm numerical-contact policy.

The original preflight batch failed before search because the old expected-model hash was paired with a newly derived model. All five refused requests/responses are preserved in `failed_attempts/preflight_identity01`, with zero native planning queries proven per unit. That is a non-scored admission-wiring failure; the five actual product units each run once after successful installed-node identity preflight. Other failed test/readiness/control attempts remain indexed in `failed_attempts.json`; no historical evidence is overwritten.

Five cases constitute an AND smoke/baseline gate, not a statistical reliability estimate. `not_evaluated`: hardware/Gazebo execution, suction retention under tilt, P0-B p04 link split, S30 full-chain safety, Line 2/3 acceleration, and ten-box sequential completion under P0-A. No safe hardware execution claim follows from a geometric certificate.

## Protected-tree interference (G0 blocked)

The before/after ledger observes **418 differences: 38 main-src entries and 380 main-install entries**, including 51 content/presence changes; the rest include mtime/mode/size metadata differences. All 21 changed non-bytecode source files match tracked main HEAD. Main commits `04ceaa43ebfb2cb76a3fa4f12f6a77881d543cbf` (18:40) and `3ee90334d767a27268a2cf206041e9fd85c0a1fa` (19:15) record independent lifecycle/OCC work. Main `log/build_2026-12-11_19-00-28/logger_all.log` records a broad build explicitly targeting main `install/`, distinct from this task's two-package isolated builds. The log command and per-path attribution are copied into the new evidence root.

The actual P0-A campaign freeze was written at 18:58:07 +08:00; the main build ended around 19:00:59, overlapping the first product unit. Therefore underlay invariance is **not** established. The P0-A native binaries themselves remained hash-pinned, and all raw accepted scene/model inputs remain replayable, but this interference prevents qualification of a clean baseline. Main source porcelain is unchanged (the same two unrelated untracked YAMLs), which does **not** imply unchanged committed source content. `install-plan-opt-base` and every protected historical evidence directory have zero SHA/mtime differences.

No protected files were restored, reverted, touched or rewritten to hide these differences. Attribution identifies the independent Git/build activity, not the person or process responsible, and does not waive the frozen G0 bar. See `protected_tree_change_attribution.json`, `external_main_build_command.txt`, and the complete before/after ledgers.


## Artifacts and closure

- Evidence root: `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211`. `manifest.json` binds the summary artifacts and per-unit raw payload inventories. `verification.json` is the machine-readable gate verdict.
- `assembly_geometry_audit.json`; `g1_controls/ctest_pytest.log`, C1..C5/C4/stale ACM results; `g2_replan/<unit>/` raw bytes, derivation, parameter/model identity, native logs, RSS, trace, certificate, independent audit and stage breakdown.
- `install_integrity_audit.json` records protected SHA/mtime comparison; `process_cleanup_audit.json` records teardown and the final read-only process scan. Main pre-existing unrelated untracked YAML files are not modified.
- `failed_attempts.json` indexes failed build/test/readiness/control wiring and the refused pre-search batch. Every actual G2 unit is retained once, including unsuccessful outcomes.
- `runtime_freeze.json` pins code/binaries; `provenance.json` and `scientific_runtime.json` pin package/receipt/interpreter/scientific runtime identities.
- No Line 2/3 acceleration or Wave B work starts on an unqualified baseline. Remaining G1 test debt and any G2 gate failure require explicit scoped closure before labeling this build `P0A_base`.
