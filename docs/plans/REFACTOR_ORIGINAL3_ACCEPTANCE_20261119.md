# Refactor closure — original three-box qualification, generation 2

User authorized completing bounded closure and Claude handoff on 2026-11-19.
Supersedes the unlaunched four-case G2 proposal for this dispatch only. Its old
stop control remains stopped; mixed seeds are not launched by this task.
Owner:test/claude/glm-5.3 (Claude Code). Parent PACKING-SEARCH-20261119, EVAL gen2.
Product commit7c5190bf plus explicit frozen actual dirty bytes. No assertion of a
clean tree or merge readiness for independent uncommitted work.

## Frozen inputs and commands

Evidence root `docs/status/evidence/refactor_bounded_closure/20261119/`.
`evaluation/commands.json` supplies exact argv for rehearsal, campaign and timing.
`evaluation/evaluator_contract.json` contains one case, original3, and all frozen
hashes; `evaluation/control.json` is the sole campaign stop/run authority.
`freeze/source.tar.gz`, `dirty.patch`, `identity.json` preserve the actual artifact.
Build receipt `build/manifest.json`; install result `install.json`.
The pre-existing `frame_contracts.py` initial_empty admission edit is deliberately
not silently committed with retirement. Its actual tested bytes and all other
source drift are archived and identity-bound. Claude must not revert them.

## Engineering entry gate

Build exit0,15 packages, no concurrent source change; install281/281; source
suite1195 collected=executed, zero failures/errors/skips,153 passing subtests.
Additional final layout tests9/9 pass after migration metadata update. The old
failed F22 inventory run is preserved, not hidden. Verify receipt hashes and
all frozen bytes before starting; any mismatch stops dispatch, no repair by test.
No need to repeat completed offline/build gates on unchanged bytes.

## Read-only execution and finite acceptance

1. Check exclusive simulation slot and residuals per `.cursor/rules/sim-lifecycle.mdc`.
   Queue if occupied; never signal foreign processes or launch a second world.
2. Execute exact rehearsal argv.600s wall budget plus90s cleanup, established
   readiness-only retry classifications. No source/config/install changes. Stop
   if readiness/capture/cleanup fails. This consumes no scored box or seed.
3. Execute exact one-case campaign argv once, fresh evidence directory. The
   original profile is the archived GEN6 three-box input, O/RGB-D, domain7,
   same geometry/margins/controller/preparation budgets. No reordered boxes,
   extra observations, retries, edits or tuning. Driver27000s, outer27600s.
4. Product PASS requires campaign case original3 classification product_success,
   runner outcome THREE_BOX_PASS, box_count3, exactly3 completed driver boxes,
   capture_complete true, missing empty and residuals_after empty. Owner PASS
   with bounded_sequence_stop is product FAIL. Missing decisive artifact is
   not_evaluated/incomplete, never a pass. This is an AND over three specified
   placements in one case, acceptable finite completion100%; it estimates no
   population reliability, capacity or performance improvement.
5. Run timing argv on retained evidence even after failure when inputs exist.
   Report all available map/candidate/contact/IK/native/trajectory/preparation,
   carry/movement/waits/observation/execution timings. Use interval unions, not
   nested duration sums; explicit residual/unassigned time. At least1 sample per
   applicable numeric stage, otherwise not_evaluated with reason. No invented
   speed/density threshold. Maintain existing failure capture contract: each
   required topic pre10s/post5s,maxgap1s,32GiB/case,20GiB free reserve.
6. Preserve failure-stage inputs before teardown. Only campaign/runner owner
   cancels its children; no rerun after scored failure. Verify zero residuals
   and final frozen hashes. Reply Result with product verdict separately from
   execution-task completion. Write report, summary.json, timings and hashes
   under evaluation/claude_eval; no new free-form log tree.

## Limits and downstream work

Claude may write evidence/role notes and lifecycle replies only. No product,
tests, tools, IDL, thresholds, launch wiring or install edits. No native re-score
of historical runs. Do not invoke the four-case packing_search_report.py on
this one-case contract: its fixed four-case requirement is a different scope.
Use the explicit conjunctive original3 decision above and existing runner/owner
artifacts. After reporting original3, stop. Mixed exploration remains separate.
