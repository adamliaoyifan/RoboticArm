# 198 agent-document findings repair

Implement the user-approved plan: freeze 198 findings in 118 files; repair
structure/naming (96), identity/status (39), traceability (58), routing (5).
Preserve original bytes and field provenance. Unknown historic facts are explicit,
never evidence of task completion. Open work uses completed_at: n/a. Restore
active links after 33 renames; never rewrite raw evidence. Preserve concurrent
work and refuse input drift. Historical imports are restricted to this frozen
baseline, with per-field reasons; new records cannot claim the exception.

Acceptance: all 198 ledger rows closed; global check exit 0 with no findings;
git diff --check passes; isolated real-entry healthy/negative controls pass;
three existing lifecycle/freshness smoke scripts exit 0; migrated role notes do
not satisfy dependency or dispatch; original digests unchanged, no new broken
active references, second migration preview has zero changes. Run each offline
case once; this establishes finite behavioral coverage, not a reliability rate.
No ROS/simulation or product behavior changes. If concurrent inputs change,
recheck before applying; do not include another worker's changes in the commit.

Evidence: docs/status/evidence/agent_contract_repair/20261117/.
Capture inputs, baseline/judge revision and dirty state, stdout/stderr, verdict,
case IDs and per-field reasons. Preserve failed controls. The finite boundary
is Markdown input -> official checker output and mailbox/thread -> lifecycle
verdict. Capture complete input/output for each case, no sampling. Budget 10 MB;
retain all original records, no teardown required. Unknown values do not certify
products; unresolved facts remain separately listed after format closure.
