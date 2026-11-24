# G12 atlas identity and actual-consumer repair

Date: 2026-11-24. Product: `9613f44cfecd553d4059b31398196695d71884fe` (implementation `98ada913`, Humble test compatibility correction `9613f44c`). Plan: `cb712c093ba6643cf67586fa864b9398780e4c30`. Engineering task: Q-20261124-6 / G12-ATLAS-BINDING, generation 1.

**O2/O3 implemented and verified within the controls below. O4 stopped at its failed native positive control; O5 remains closed. No new scored case, Gazebo launch, release, or Claude live dispatch. Historical reports, receipts and verdicts remain unchanged.**

## Implemented boundary

- `luggage_description.atlas_model_identity` owns a versioned, ROS-free atlas reuse identity. It preserves all URDF/SRDF bytes except the exact parameter-text span of the recognized Gazebo control plugin. It measures the referenced meshes and controller YAML by package, relative path and actual content SHA-256. Unknown rules, unresolved files and differing runtime resolver/path targets fail closed.
- `atlas_qualification` explicitly migrates the original source-qualified artifact to a separate v2 receipt. The original v1, NPZ/YAML, source URDF/SRDF, MD5 dependencies and qualification remain bound and unchanged. Runtime loading never writes or upgrades receipts. v1 retains its strict raw-identity behavior.
- `EndpointModel.model_sha256`, issued plan identity, current scene/attachment validation and raw execution certification retain their original meaning. Reuse identity grants no motion permission.
- Launch preflight and prepare use the same real loader. `required`, `optional`, `disabled` are explicit; the compatibility default stays optional. The new experiment must explicitly choose required.
- Prepare publishes post-wiring activation through a read-only existing ROS parameter service. Required readiness checks the runtime raw identity and qualified artifact before other work. No new ROS IDL. A configured path is not sufficient for activation.
- Documentation and the production installation inventory were updated with the implementation. Four new runtime modules and one new receipt explain 291 → 296 install checks.

## Verification and exact evidence

Groups overlap; do not sum these counts into a unique-test total.

| Check | Actual result | Durable artifact |
|---|---|---|
| Source identity/mode controls | 30 passed | `identity02.xml` |
| Affected source regression | 185 passed | `focused01.xml` |
| Affected installed regression | 185 passed; zero source product imports | `focused_installed01.xml`, `focused_installed_imports.json` |
| Original regression plus new readiness cases | 459 passed, zero fail/error/skip; old 455 exact IDs plus four declared cases | `regression01/regression.xml`, `regression_rejudgment01.json` |
| Current native atlas/prepare fixture | 25 passed | `native_atlas02.xml`, `native_atlas02/manifest.json` |
| Real S20 C1–C13 variants | 24 passed against the original qualified artifact and archived/current expanded models | `real_identity02/summary.json`, `controls.jsonl` |
| Raw certification C14 | Covered by the installed identity regression's real certification-response boundary; not a new deployed six-leg run | `src/luggage_planning/test/test_operation_atlas_identity.py::test_c14_current_native_certificate_still_requires_raw_model` (see XML for exact collected ID) |
| Real installed composition and prepare | Actual reader = router reader = hints reader; standard GetParameters returns required/active; SetParameters refused | `installed_consumer03/summary.json`, `runtime/launch.json`, `prepare_parameters.json` |
| Installed modes | A2/A3 required missing/corrupt fail during composition; A4 optional actual owner falls back; A5 actual owner disabled; zero Prepare/motion calls | `installed_modes01/summary.json` |
| A6 | Real post-wiring activation boundary rejects disconnected router; installed driver readiness negatives reject inactive/mismatched status. This is a boundary injection, not a naturally failing launch | `installed_modes01/summary.json`, four named readiness cases in regression XML |
| Final build | 15 packages; exit 0; 13.33s; no concurrent source changes | `build02/manifest.json`, `build02_driver.log` |
| Final installation | 296/296 | `install02.json` |
| Shared semantic assets | Four explicit links, 137 files; content/topology verified | `asset_receipt.json`, `assets01.log` |
| Old analysis/report | SHA unchanged | `engineering_verification.json` |

The native atlas fixture uses a synthetic six-axis robot with real KDL/OMPL/native certification; it proves current endpoint/activation behavior, not S20 deployment or product-cycle feasibility. Installed imports and current model/resources are checked separately.

The real installed launch expanded the model with the existing named initial joints and exact scene configuration. Source raw identity is `51df00b411c9bbf57390a2a256828d195b637becd2b3ab31a5f77a49005624a5`; old archived runtime is `ceb53554baadaae4be9db47a3aa96fd91439dd6968b788378b7ed26d6070c890`; new runtime is `4eddbce3d54f1e48f5a9cfddaa3839f1087bca9a2650046168d856bc93a7383b`. The qualified reuse identity is `b1aca7872277bf0fa5ae1984aa86f99a4d1bb9e9f0158be6d840a754f2cfe10a`, binding 13 mesh resources and one controller YAML. Launch composition took 0.061s; actual prepare initialization took 0.129s in this one offline control. These are measurements, not latency guarantees.

## O4: carry evidence and stop

1. `audit_carry_inputs.py` verified gzip/raw digests, typed CDR, model and scene binding for all **384 archived IK requests/responses, eight carry branches and four local inputs**. All historical IK responses were NO_VALID_IK. See `carry_inputs01.json`.
2. `carry_replay_inputs.py` reconstructed the actual production router's target/seed order: **384/384**, target translation/rotation errors <1e-12. Native baseline requests would reuse the original serialized target/scene/budget verbatim; the 1e-12 check qualifies reconstruction only. See `carry_parity01.json` and its pre-native dry-run bounds.
3. A separate enumeration-only control with the qualified reader produced **192 atlas queries**, 176 reachable/16 marginal proposal statuses, **192 additional atlas seeds**, and **576 offered seeds**. No native result was fabricated: its refusal stub exists only to enumerate the entire stream. This proves seed availability, not current loaded-arm reachability. See `carry_seed_inventory01.json`.
4. The native run made **one positive-control RPC**, before either comparison arm. Target was exact FK of an archived certified local place-entry endpoint, seeded by those same joints, using the unchanged archived carrying scene/model and original **0.2s** budget. Result: `DEADLINE_OR_CHECK_CAP`, `complete=false`, **0.33378523s**, **zero checked states**. Response raw identity matches; the scene has **4,092 world objects + one attached object**. See `carry_native01/summary.json`, request/response CDR, node logs, and `native_control_audit01.json`.
5. Per the plan, the control failure stopped the comparison. **Both eight-branch arms, limit/collision controls, connections and full product motion are not_evaluated.** Counts: 1/1,024 native IK; 0/32 connection; 3.66s run including owned teardown; both native children exit 0. No budget increase, warm-up retry or second native attempt.

The observation proves that this invocation failed to complete under its requested budget. It does not isolate scene construction, cold initialization, scheduling, KDL or collision cost; current diagnostics lack those stage timings. It does not prove permanent infeasibility or that the atlas cannot help. Atlas refusal and carry failure remain separate causal statements.

## Preserved unsuccessful engineering attempts

| Artifact | Outcome and correction |
|---|---|
| `identity01.log/xml` | Collection failed on auto-loaded unrelated pytest/fixture imports, before product tests. Runner then disabled plugin autoload and supplied fixture paths. The original pre-correction runner bytes were not saved; the raw failure is preserved and is not counted as a passed run. |
| `native_atlas01.xml/log` | 24 pass/one newly added control failed because Humble Node has no list_parameters method. Test-only correction uses supported get_parameters_by_prefix; final test commit is recorded above. No product assertion relaxed. |
| `regression01/summary.json` | Original aggregator remains false because its old expected set is 455. The raw test process exited 0 with 459 passing IDs. A separate saved rejudgment checks exactly old455+declared4, with no test rerun. |
| `installed_consumer01.log` | Probe assumed Node executable substitutions, but this installed API returns a string. Attempt script preserved. |
| `installed_consumer02.log` | Probe treated composition's returned runtime subset as its full launch manifest. Actual owner had initialized; probe failed on missing key. Corrected probe reads its newly written launch manifest. Attempt script preserved. |
| `real_identity01.log` | Offline mutation helper omitted DOTALL for a multiline camera-joint block; script stopped before full matrix. Attempt script and generated inputs preserved; corrected matrix uses durable per-control rows. |
| `carry_native01/` | Actual failed positive control, not a harness pass. Not retried. Original executed script preserved as `run_carry_replay_attempt01.py`. |

The carry script's unexercised atlas-tag parser was corrected in the new non-running version (atlas branch IDs contain colons). `--dry-run` maps all 576 offered tags; native execution is explicitly disabled pending a revised plan. Do not mistake this dry-run for a second native attempt.

## Status and next boundary

| Objective | Status |
|---|---|
| O1 identity cause | Previous independent audit retained |
| O2 portable reuse | Finite implementation/control scope passed |
| O3 actual activation | Installed positive/mode/boundary scope passed; no live startup claim |
| O4 carry comparison | Blocked at positive-control deadline; remaining units not_evaluated |
| O5 fresh qualification/product ladder | Not ready; no release/bundle/live task issued |

Next work must first add stage timings at the existing native diagnostic boundary and freeze a bounded control plan that distinguishes cold initialization from solver/checking time. Preserve the failed control and its 0.2s request; do not increase budgets or count a later completed invocation as erasing this failure. Qualify the same-problem positive and limit/collision controls before either arm. If a new plan allocates work, count the already spent RPC and separately name new variants; do not rewrite this generation or retrospectively grant calls.

No search ordering, branch caps, payload envelope, support/release/unknown semantics or safety margin changed. Optional fallback remains compatible. Original g2 FAIL, later not_evaluated cases, prior P1 mechanism status and all other historical verdicts are retained.

## Prevention and reproducibility

The existing validation architecture rule distinguishes raw execution identity from portable asset identity. The executable prevention now lives at the shared identity/loader boundary (C matrix), real post-wiring status and required driver gate (A matrix). This catches the demonstrated install-prefix refusal and a qualified-but-unwired reader; it cannot certify carrying or capacity. No duplicate skill or general manifest framework was added.

All runnable scripts used for this change are saved beside the report, with the disclosed early-runner exception above. Test commands use the isolated `scripts/production/run.sh` and `run_installed_controls.py` referenced by the import receipts; source-only development commands are distinguished. Inspect `manifest.sha256` before replay. Output paths intentionally must not already exist. **Do not rerun native scripts or scored cases from this report without the next frozen plan.**

The source commits were fast-forwarded into the primary working branch, preserving other agents' dirty files. The tested installation is `/home/adamliao/.cache/elfin-g12-atlas-binding/install-production`; it does not silently replace or re-freeze historical prefixes. Only copied COLCON_IGNORE discovery markers were dirty during the final isolated build. The untracked primary native-cycle test was not copied into this generation.
