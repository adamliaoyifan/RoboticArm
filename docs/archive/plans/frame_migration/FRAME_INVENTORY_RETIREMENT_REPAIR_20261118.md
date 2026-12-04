# 2026-11-18 -- Repair retired frame inventory pointers before gen2 acceptance

## Scope and ownership

- Parent: POST-REFACTOR-ACCEPTANCE-20261118.
- Subtask: FRAME-INVENTORY-REPAIR; generation 1; eng/codex/gpt-6.
- Base: `5522e812faa30f4568666f6eab6fc676f31a982d`.
- Exact plan revision: the commit introducing this file, pinned in its thread.
- User constraint on Claude remains: measurement only, no source changes.
  This bounded maintainer repair belongs to Codex, not the acceptance tester.

Attempt01 exposed F19's deleted VerifyPlacedBox IDL pointer. A complete source
pointer scan also finds F24's archived ROS1 packing reference. The invariant is:
all required F01-F26 obligations remain in the inventory, and every current source
pointer resolves to an actual authority; obsolete proofs cannot become fresh.

Allowed changes: `docs/architecture/frame_interfaces.json`, nearby
`docs/architecture/frame_contracts.md`, focused official-CLI regression in
`src/luggage_description/test/test_frame_contracts.py`, and own lifecycle/evidence.
No checker algorithm, product runtime, IDL, launch, thresholds, shared install,
old failure artifacts or other agents' dirty files may be changed. Do not restore
retired IDL/ROS1 files. Leave backup prefixes and hardware_pick dependency alone.

F19 should describe retained Add/Remove v1/v2 consumers, remove retired verify
transport, and remain pending without new runtime proof. F24 should describe the
archived reference and retain current installation declarations as its active
source authority; keep F24 pending. Archive paths are historical context, not
current runtime authority. Do not delete required rows or fabricate proof.

## Acceptance and procedures

All work is offline on this machine through existing production/run.sh. Freeze
HEAD, full dirty status and exact relevant input bytes before editing into
`docs/status/evidence/frame_inventory_retirement_repair/20261118/` (new path).
Preserve attempt01's reports/JUnit unchanged and record their hashes.

| Check | Input/sample | Required result |
|---|---|---|
| Original baseline | Original inventory, official CLI once | exit1; F19 invalid source pointer; no passing verdict; original input/output durable |
| Source inventory | Every pointer across all 26 rows | zero missing pointers; F01-F26 set unchanged; F19/F24 pending |
| Baseline after | Current inventory + fixed 50-case suite once | official CLI exit0, baseline_pass=true, cases.json exactly 50 all pass |
| Migration after | Same current input once | exit2, baseline_pass=true, migration_ready=false, F19/F24 pending; no manufactured migration pass |
| Negative controls | Restored retired F19 pointer and archived F24 pointer, each once | same official CLI exit1; named F19/F24 invalid source pointer respectively |
| Focused regression | test_frame_contracts.py once after edit | every collected parent case executes; zero failures/errors/skips; new official CLI controls pass |
| Product preservation | Actual product/launch/IDL/test-tree changes outside allowed test | zero agent-introduced changes; no sim/native/hardware processes launched |

Exact CLI: `scripts/production/run.sh python3 scripts/check_frame_contracts.py
--mode baseline|migration --inventory INPUT --output NEW_DIRECTORY`.
Tests: `scripts/production/run.sh python3 scripts/production/test_source.py -q
src/luggage_description/test/test_frame_contracts.py --basetemp=E/cases
--junitxml=E/junit.xml -o cache_dir=E/pytest-cache` (E absolute evidence path).
Use `scripts/validation/gate_controls.py` with an evidence-owned matrix and a
transparent adapter that launches this actual CLI and normalizes its JSON verdict;
never replace the official CLI with a private checker call. Preserve raw results.
Each command has a 60s bound; total offline work budget 15min excluding edits.

Finite deterministic AND, one sample per input, zero failures allowed; no product
or statistical reliability qualification is encoded. No scarce simulation budget
is consumed. Failed controls retain exact input/argv/raw stdout/stderr/JSON before
repair or retry, under a separate attempt path; never overwrite the first failure.

## Evidence and prevention

T0: revision, dirty inputs, hashes, environment, argv, begin/end/exit, artifacts.
T1: input inventory/suite identity, case/rule/verdict and per-case actual/expected.
T2 trigger: nonplanned verdict, exception, missing pointer or evidence; retain the
entire small JSON input and CLI output/manifest plus JUnit/basetemp. Window is
the synchronous request-to-result command. JSON/text/tar/XML, maximum 512MiB;
do not silently truncate. No sensor bag or runtime T3 is needed.

One case-to-cause-to-prevention report will connect F19 and F24 to deletion without
inventory/gate synchronization. Update the existing inventory maintenance contract
with actual gate invocations, not a second policy tree. The focused test must fail
when either removed pointer returns. It cannot establish runtime frame adoption.
JUnit/subtest units in attempt01 are reported separately, without rewriting raw
evidence or silently changing its aggregate verdict.

On pass, commit only owned files, write an eng note, complete the repair thread.
Then reviews issues O-RGBD-INTEGRATION generation 2 with an exact new plan commit,
repair dependency and explicit reuse/retest matrix. Claude still cannot repair.

## Pointers

- `docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md`
- `docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md`
- `docs/status/evidence/post_refactor_acceptance/20261118/attempt01/`
- `docs/architecture/validation.md`
- `.agents/skills/elfin-regression-closure/SKILL.md`
