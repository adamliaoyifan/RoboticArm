# P1–P3 implementation and verification

Product commit: `3aa606dc696d875cc4fd48d4b0bd898ff9da120b`. Plan commit: `185c32afeacea6a628079bc6050fe31d1947b854`.
Engineering implementation and deterministic integration controls: **pass**.
Deployment benefit, full cycle, original3, mixed sequence, capacity and reliability: **not_evaluated by this task**. Historical verdicts remain unchanged.

## Module placement and ownership

| Feature | Insertion point | Ownership and boundary |
|---|---|---|
| P1 targeted observation | Qualified preparation refusal, before physical pickup | Planning produces candidate/map/request-bound unknown needs and a focused recovery policy; the cycle adapter supplies existing guarded motion and fresh detection/map preparation. A plain search failure never authorizes motion. |
| P2 verified clear region | O map initialization/authority boundary | A typed owner transaction applies only complete cells within uncertainty-eroded surveyed bounds. Sensor occupied and immutable structure win. Expiry, disturbance/release revocation, identity and write-ahead replay history stay inside the owner. |
| P3 deployment structure | Deployment geometry export → O configuration → snapshot composition | Immutable CAD/metrology boxes are projected once onto the exact O grid. Placement and full-arm collision-scene construction consume the same composed volume. Structure is neither sensor observation nor cargo support. |

The convex legal hull stays separate. Unknown semantics, existing safety margins, release/support thresholds and physical motion authorities are unchanged. Optional priors and additional P1 jobs are not enabled in the existing production profile.

## Implementation details that prevent second-order failures

- One task-owned deadline and total motion allowance cover pickup recovery and container observation; a new detection/prepare ID cannot renew them. Every P1 job reserves outbound and pickup-return motions. The actual dispatched pickup counter is cumulative, not an RPC count.
- Need generation checks later known gates and occupied overlap even when the original predicate first reports unknown. Actual ROI sensor changes, including newly discovered occupied cells, count as information; only new preparation can decide legality. Prediction never writes free cells.
- Shared visibility/eye geometry lives in planning geometry. Simulation facades retain supported imports. Planning does not depend on a simulation package; each new policy/owner module has a focused responsibility.
- P1 outbound prediction and both MoveGroup requests include the measured pickup box as a request-local obstacle, as well as the entire unknown interior guard. Spawn geometry supplies no evidence.
- P2 writes/fsyncs a bounded locked ID journal before granting authority. A failed durable write grants nothing. Restart loads tombstones only; it cannot resurrect a survey before a checkpoint. The ROS-free CLI remains an explicitly ephemeral replay interface.
- Physical release is recorded before revocation RPC. The target withdraws only clear-space authority, never fabricates occupied evidence. Remaining legs require fresh native checks after an authority change; old certificates remain immutable.
- Provenance flows through native cells, surface counts, Python assembly and wire identities. Prior cells do not inflate observed coverage; structural cells cannot become elevated cargo support. Sensor misses and empty declarations cannot erase structure.
- Added ROS provenance/owner fields change CDR layout. The dependency closure is rebuilt together. Historical CDR requires its archived IDL/build; no binary compatibility claim is made.

## Verification and measured scope

| Check | Result | Evidence |
|---|---|---|
| Final installed Python controls | 453 passed, no failures/errors/skips; 1 explicit exclusion | `installed_controls_final03.log/.json/.xml` |
| Installed unknown-blocker probe | 2 passed, disjoint from the 453 | `installed_probe.log/.json/.xml` |
| Product import provenance | 235 installed modules in main run; zero source product imports in both runs | runner JSON records |
| Native P3/core baseline | 13/13 CTest suites passed, 131.19 s | `p3/native03.log` |
| Native suites affected by later durable history change | Four unaffected outcomes passed in first run; corrected P2 fixture suite then passed: 5/5 latest outcomes | `p2/durable_native01.log`, `p2/durable_native02.log` |
| Installed native owner and real Python snapshot reader | 10 main RPCs, apply/read/revoke pass; journal proof, preserved structure/sensor occupancy, owner exit 0 | `native_services04/` |
| Final production build | 15 packages, exit 0, 9.439 s, no concurrent source changes | `production_build07/manifest.json` |
| Installed Python syntax | 906 files valid | build manifest |
| Install/source parity | 291/291, zero mismatches | `install_check03.json` |
| Final source binding | 2,351 build-source files unchanged after build | `final_source_binding.json` |

The finite-control aggregation is AND over 455 distinct collected Python cases, with latest applicable native outcomes reported separately. It encodes no population reliability target. There were no scored/live Gazebo cases. The excluded existing archived full-model transport test is not counted as passed; its historical environment/IDL must remain bound to its own evidence. The synthetic native node is not a physical or Gazebo motion test.

Reproducible final commands:

```bash
bash docs/status/evidence/p1_p3_implementation/20261122/verify_installed_final.sh
ELFIN_CONTROL_RUN_RECORD=docs/status/evidence/p1_p3_implementation/20261122/installed_probe.json scripts/production/run.sh python3 docs/status/evidence/p1_p3_implementation/20261122/run_installed_controls.py src/luggage_packing/test/test_unknown_blocker_probe.py --junitxml=docs/status/evidence/p1_p3_implementation/20261122/installed_probe.xml
scripts/production/build.sh --evidence NEW_BUILD_EVIDENCE_DIRECTORY
scripts/production/run.sh python3 scripts/production/check_install.py --output NEW_INSTALL_CHECK.json
ctest --test-dir /tmp/p1-p3-observer-core --output-on-failure
```

The native core build uses `src/uld_occ_observer`, ROS disabled, testing enabled, Release; final binaries were rebuilt before the affected CTest run. The installed native service replay uses `ROS_DOMAIN_ID=207`, the installed production environment and `native_prior_services.py NEW_EXCLUSIVE_EVIDENCE_DIRECTORY`; the script creates a synthetic model/config and saves owner launch identity and CDR. Use new output directories, preserving historical attempts.

## Case → cause → enforced prevention

| Case | Mechanism / risk | Prevention and proof boundary |
|---|---|---|
| Old all-empty vs later sensor structure | Different evidence between preparation and execution | One source-owned composed volume and authority identity; installed reader and native owner controls prove finite consistency, not field geometry correctness. |
| Unknown early return hides a known obstacle | A naive recovery trigger could observe for a candidate already invalid elsewhere | Read-only exact-intersection probe plus remaining known gates; producer controls distinguish unknown-only from later occupied/release rejection. |
| Recovery nested counter renewals | Request/RPC counters do not represent task motion lifetime | Shared monotonic allowance and cumulative dispatched-motion accounting; nested/deadline/cap controls. |
| Optional prior leaks into coverage/support | Consumers could confuse a declared/structural cell with sensor free or cargo support | Source provenance and separate sensor-known counts through actual native surface and Python collision input controls. |
| Crash before checkpoint | An old verification ID could be replayed after memory loss | Locked write-ahead journal, no-free-on-write-failure and tombstone-only restart controls. |
| Extra pre-pick view after spawn | Startup-only guard could omit the real pickup box outside the ULD | Exact measured-domain obstacle in outbound/return MoveGroup scene diffs, with behavioral request inspection. |

## Failed attempts retained

Intermediate logs are preserved, including native config/entry errors, early owner-service harness argument/spinning errors, cumulative pickup-counter and merged-object fixture assumptions, durable-history fixture `NO_DATA`, runner fixture NameErrors, and pickup-guard fixture validity/native-array comparisons. The final outcomes above supersede only the affected implementation controls; no historical product run is rescored. Earlier CLI failures retain their inputs/control files where captured. Do not add these repeated controls to the final 455 unique-case count.

## Identity and deployment limits

Build evidence binds the working tree, including pre-existing unrelated `frame_contracts.py` edits and an untracked native-cycle test. Those files are not part of product commit `3aa606dc696d875cc4fd48d4b0bd898ff9da120b`. `owned_files.json` binds this task's 85 whole-file changes; the extra AGENTS row was staged separately without the user's unrelated edits. `final_source_binding.json` distinguishes indexed and working AGENTS bytes. The repository was not clean, and bare commit identity is not claimed equal to the entire tested tree.

Actual ULD CAD/metrology, a current uncertainty-bounded partial entry survey and its scene/calibration identity remain unavailable. Fixture sources are explicitly synthetic. P1 must be enabled within a measured task allowance; P2 requires durable instance-owned storage; P3 needs a reviewed projection. Fresh live evaluation must freeze this wire/build/config/input closure and preserve failure-stage artifacts. No deployment constants, safety thresholds, capacity gains or success rates are inferred here.

Architecture and activation guide: `docs/architecture/observation_priors.md`.
