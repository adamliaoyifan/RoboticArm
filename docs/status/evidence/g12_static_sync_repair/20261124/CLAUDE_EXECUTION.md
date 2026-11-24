# G12 linked-assets single/multiple-box execution

## Inputs and no-edit rule

Read PLAN.md, dispatch_bundle.json, FREEZE.json, reuse_identity.json and the
dispatcher reviews note. Product revision is 347f0f9b3
in /home/adamliao/.cache/elfin-g12-static-sync. Primary workspace dirty/untracked files
are not tested inputs. Do not delete the excluded untracked native-cycle test.

Claim G12-LIVE-ASSETS generation2 through agent_start.sh (new thread). Evaluation output is only this
directory's claude_eval/. Preserve every command argv/cwd, start/end/exit and
stdout/stderr. Read bundle['commands']; execute each argv as an array with
cwd=bundle['cwd'], no shell rewriting or source overlay. Do not rebuild, edit,
retune, rewrite hashes, alter release or replace probes. Shared assets are
allowed references; their contents and link targets are frozen throughout.
Any new defect is recorded, not repaired by the evaluator.

## Repair scope and evidence

Read REPORT.md and engineering_verification.json before running. Old independent
T1/T2 findings are reused only for unchanged prior-authority mechanisms,
with exact source identity recorded in reuse_identity.json. This is NOT a
claim that all product bytes are unchanged. Fresh installed regression455,
owner36, changed-scope59, rebuilt native13, native owner42+5 RPCs and six real
static-sync service controls cover the new generation. No suite is silently
retried. Prior startup failure consumed zero product units and remains INCOMPLETE.

## Sequence

1. Execute commands.verify, commands.assets and commands.install once. Require
   passed=true, four links/137 files,291 checks; compare all FREEZE.json anchors
   independently. Old T1/T2 are expressly reused by exact hashes under the
   scoped reviews ruling; do not rerun the flaky455 suite as a release tactic.
2. Acquire the exclusive simulator slot. Check processes, bridges, GPU users,
   pidfile; wait for foreign work, never terminate it. Execute commands.rehearsal
   once. Only its existing coordinator may perform recognized URDF retries
   within600+90s. Require STARTUP_READY, scored_units=0, zero residuals, complete
   capture and identity equal to bundle.rehearsal_identity_sha256. An unrelated
   startup failure blocks before scoring and consumes no product sample.
3. Execute commands.live_entry_check and commands.verify. They must both exit0.
   Release file must have dispatcher reviews authority, exact bundle/asset/
   engineering-rehearsal/T1/T2 hashes. No self-release. Fresh evaluator readiness
   must be <=60min old. Save all failed preflight results; do not retry a failed
   scored case or change any file to make a gate pass.
4. Execute commands.main exactly once. Existing owner serializes coverage1,
   original3 and mixed seed0/1/2 (10 boxes each), always fresh worlds. It enforces
   1/1 and3/3 product gates. The new admission gate additionally audits a
   predecessor before permitting its successor. Failure at coverage1 or
   original3 stops later cases. A safely bounded mixed-search/observation stop
   may proceed to the next distinct seed; execution/capture/identity failure
   may not. Never launch simulation.py manually or restart the owner.
5. Irrespective of owner exit, execute commands.audit_cases[id] once for each
   launched case with a run and driver manifest. This invokes actual frozen
   timing_report/failure_window/lidar_evidence CLIs and preserves outputs even
   when they fail. Existing audit summary is consumed, not overwritten. Missing
   manifests mean not_evaluated with exact paths; do not fabricate summaries.
   Audit failure blocks capacity. Read run-owned suction/reference audits too.
6. Capacity prerequisite: main_owner_result.verdict==PASS; all5 cases have valid
   terminal/capture audits; seed0 has exactly10 completed successful boxes and
   BOX_LIMIT_REACHED. Check admission using the frozen first capacity_contract
   case argv with `--check-only` appended (no child). If permitted, execute
   commands.capacity exactly once, then commands.audit_cases.capacity30.
   Otherwise leave capacity30 not_evaluated with its exact prerequisite. No
   substitution, renaming or retry. This is a fresh30-box seed0 sequence whose
   first10 match the earlier10-box case; recurrence is a predeclared longer
   workload, never a retry after failure.
7. After every terminal owner, verify assets and protected bytes again, verify
   zero owned residuals, preserve evidence before teardown. Stop only the owned
   stack via its owner/stop_sim.sh. Never kill foreign processes. No background
   stack may remain when closing the task.

## Stop and report

Keep four verdict columns: owner / capture / P1 mechanism / product. Report
per-case launched/completed boxes and all earlier failures unchanged. Need count0
means P1 not_evaluated, even after product success; useful-gain recovery requires
its own fully bound live sample. Deployed P2/P3 remain not_evaluated; offline
synthetic controls do not supply real geometry authority.

Store REPORT.md, summary.json, commands.jsonl, per-case audit JSONs, P1 sample
ledger and manifest.sha256 under claude_eval/. Independent conclusions must use
actual raw manifests/CDR, not just an owner's PASS label. Record run/box/map/
candidate/branch identities and missing replay inputs. Include timings and
packing metrics from PLAN.md, explicitly marking unavailable metrics. Separate
concurrent time spans and unassigned wall time. No latency/reliability gain
claim without matched baseline measurements.

Stop reasons: observation_insufficient, search_budget_exhausted,
execution_failure, no_feasible_position_in_tested_scope, capture_or_resource_limit,
box_limit_reached. Report the tested successful prefix per seed and why it
ended. A max30 cap or search refusal is never a physical capacity upper bound.
The single/three-box qualification is a finite functional AND, not a success
rate estimate. Preserve every attempted case, no best-attempt aggregation.

Close with a test role note and thread Result via agent_complete.sh. Product
failure or incomplete capture => blocked Result, while task execution may be
complete. Do not reopen g4/g5/g6/g7/g8/g9/g10/g11 historical verdicts.
