# 2026-11-18 -- O/RGB-D post-refactor acceptance, generation 2

## Immutable lineage and scope

- Parent: POST-REFACTOR-ACCEPTANCE-20261118.
- Subtask: O-RGBD-INTEGRATION; generation 2; owner test/claude/glm-5.3.
- Base revision: `81840996996382d166421e959d458425cb460efe`.
- Dependency: FRAME-INVENTORY-REPAIR generation 1, passing commit above.
- Exact plan revision: commit introducing this file, pinned by dispatch.
- Supersedes gen1 for new execution; preserve gen1's blocked Result and raw data.

Inherit commands, CP0-CP7, fixed test file list, input/profile, parameters,
evidence/dump matrix, budgets, stop/teardown, thresholds and reporting rules from
`docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md` at
`4a5e2d087c42a232cf224645e1a57bfa92b5f25e`, with only the explicit amendments below.
Read both documents. This generation does not permit Claude to repair anything.
Keep packaging and dependency deployment unchanged. No product code, tests,
config, IDL, tools, model, install surgery, new links or threshold edits.

The live workload remains the full-model observed O/RGB-D **simulation** route:
one no-motion startup rehearsal followed by one carryon×3 case in a fresh world,
only after scoped prerequisites pass. No hardware qualification, G/Livox/Atlas
independent requalification, ten-box test or capacity claim.

## Reviewed repair and unchanged debts

Only inventory F19/F24 authority, nearby docs and one official-CLI regression test
changed. Every actual boundary ID remains (27 total, including F27), F19/F24 stay
pending, no fake proof. Official CLI controls demonstrate baseline exit0 and
independent restored-pointer exits1; migration correctly refuses readiness exit2.
Repair report and identity evidence:
`docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md` and
`docs/status/evidence/frame_inventory_retirement_repair/20261118/verification.json`.

Backup prefixes are still untouched. The absent elfin_trajectory_executor is
also untouched. hardware_packing includes hardware_pick, which resolves that
dependency eagerly: an outer show-args success does not prove real-cell launch.
The selected Gazebo operation composition does not call that hardware launch.
Keep the hardware/deployment issue visible; do not generalize a simulation pass
to real hardware readiness.

## Reuse/retest matrix and acceptance

Use fresh evidence `docs/status/evidence/post_refactor_acceptance/20261118/attempt02/`
(if occupied, choose a new immutable attempt name and record it); A is absolute.
Do not overwrite attempt01, its role results, manifest or individual artifacts.

| CP | Gen2 procedure | Decision rule |
|---|---|---|
| CP0 | Fresh snapshot of revision, dirty bytes, all used source/tool/config/dependency identities and environment; source/archive protection as gen1 | Base descendants may contain only this plan, coordination/reports/evidence. No unplanned runtime input changes. Drift 0, exclusive slot available. Generated __pycache__/.pytest_cache excluded explicitly, never source/config changes. |
| CP1 | One fresh existing production build and full install checker plus the gen1 supplement | All existing CP1 gates unchanged: build pass/concurrent=[], all >=261 install checks pass, six import identities and retired IDL checks pass. Build is necessary because the receipt hashes tests too; never reuse the old build receipt after test edits. |
| CP2 | Collect then run exactly the gen1 file list, including newly added test in test_frame_contracts.py | Expected parent set = attempt01's exact 393 collected IDs plus FrameContractTests::test_official_cli_rejects_retired_inventory_sources, total 394. Match exact identities; zero parent failure/error/skip and zero failing subtests. Record each unit separately, do not add counts across units. |
| CP3 | Reuse attempt01 native 11/11 only after the identity proof below | Label evidence_reused=true, new_runs=0. If identity proof fails, mark not_evaluated and stop dependent live work; do not silently treat old evidence as current. |
| CP4 frame | Rerun real baseline/migration CLI with the repaired current inventory | baseline exit0, all 50 actual cases pass; migration exit2 with baseline_pass=true/migration_ready=false and current pending list is the expected global refusal. No global migration qualification. |
| CP4 other | Rerun call_routes and all three show-args commands from gen1, retaining actual results | No-node/static scope stays explicit. Missing hardware executor remains a recorded failure, not an accepted pass. If it remains confined to unexecuted hardware launch, it does not block this simulation under gen1's explicit CP4 clause; uncertainty or any selected-simulation path impact stops CP5/6. |
| CP5 | One fresh no-motion rehearsal with the exact gen1 profile/deps/flags, current build receipt | Same startup/capture/identity/owner gates, no extra retry. Do not enter CP6 unless healthy. |
| CP6 | One fresh full-model three-box simulation with exact gen1 command/parameters | Same 3/3 completion, per-box evidence, native/support/enclosure/freshness admission, post-view, no residue and capture gates. Original 0/3 sample budget was unused; this is the first live attempt, not a rerun of a failed product sample. |
| CP7 | Report all metrics, raw sample values, suspected errors and global debts | Keep overall fail/incomplete if any diagnostic still fails. A recorded THREE_BOX_PASS is only that scoped case, not all-project acceptance. Do not emit the gen1 all-checkpoints pass marker while CP4 hardware or other required items remain unresolved. |

CP3 identity proof must enumerate: actual source/test fixture/port dependencies,
installed O and three native executables/shared libraries, generated interfaces,
fixture model/config, Python/ROS/runtime environment, and relevant command/env.
Compare old manifests/hashes to current files after CP1, not merely commit labels.
Preserve the 11 original case IDs, 383 CDR records and 46 paired requests/responses
as old observations, never as new runs. Current input changes are limited to the
unrelated inventory/docs/CLI test; if other byte differences are found, report
them. If dependency completeness cannot be established, do not claim valid reuse.

For CP2, derive parent verdict from every retained JUnit testcase and its failure/
error/skipped elements; count nested failure elements and pytest subtest outcomes
separately. Case identity completeness is an independent expected set. A failure
record anywhere remains a failure even if its parent is reported passed by a
pytest subtest plugin. Preserve stdout/stderr and JUnit unchanged.

CP4's original summary error is corrected by review, not by rewriting evidence:
both old cases.json files already contain 50 passing geometric cases; inventory
validation failed afterward. Gen2 must report cases executed and inventory/gate
outcome as separate stages. There is no newly relaxed geometry threshold.

## Procedure, evidence and stopping

Claim gen2 with agent_start.sh and exact route before writing/running. Acknowledge
the gen1 supersede stop with agent_mailbox.py stop-ack using the actual owner,
then ignore the old generation for new execution. Do not impersonate another model.

Use all exact gen1 commands and fixed TEST_FILES, with A pointing to attempt02 and
the current `A/build/manifest.json`. Native command is not rerun when reuse is
proven. The default selected profile and DEPS remain pinned as in gen1; do not
modify copies, add recovery, switch render/backend or create dependency overlays.

Per-generation limits: build 1, CP2 1, each CP4 command 1, rehearsal 1, three-box 1;
unchanged resource deadlines and total retained size 96GiB / free disk >=100GiB.
The prior native fixture and deterministic repair controls consumed no simulation
sample. No manual product retries or fix-in-test actions. A failed prerequisite,
source drift, capture gap, unsafe/residual process or unknown dependency impact
stops dependent work with durable stage evidence; missing capture remains
not_evaluated. Do not add instrumentation to resolve missing data in this task.

Report inherited functional/candidate/quality/timing/resource metrics and stop
reasons with measured source and denominators. Unknown candidates/failed branches
stay unknown; no fabricated reachability or box-full conclusion. Diagnostic
capture is not a clean latency benchmark. Same one-sample deterministic AND and
no reliability/capacity extrapolation. No unapproved numeric quality/time bar.

Artifacts: REPORT.md, summary.json with reuse/retest and verdict units, per-box
JSON/CSV, issue ledger, archive/hash/command manifests, all original boundary
payloads under A, and a test role note with status done|open plus Pointers.
If overall incomplete, finish via blocked Result even when the scoped three-box
case passes. Only an actual all-required-gates pass permits passing completion.

## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md` at 4a5e2d087c42a232cf224645e1a57bfa92b5f25e
- `docs/agents/discuss/2026-11-18_1151_frame-inventory-retirement-repair-g1.md`
- `docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`
- `docs/status/evidence/frame_inventory_retirement_repair/20261118/attempt01_review.json`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt01/`
