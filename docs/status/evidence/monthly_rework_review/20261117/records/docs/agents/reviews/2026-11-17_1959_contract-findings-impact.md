# 2026-11-17 -- Impact of the 198 agent contract findings

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the existing diagnostic contract-check snapshot to answer the user's
acceptance-impact question. Its 198 findings cover 118 files, all under
`docs/agents/`; these are document-contract findings, not 198 runtime defects.
No historical documents or robot behavior were changed for this review.

The mutually exclusive breakdown is:

| Category | Count | Fields or checks |
|---|---:|---|
| Structure and naming | 96 | Pointers 42, filename 33, Summary 21 |
| Identity and status | 39 | status 22, model 8, cli 4, role 3, agent 2 |
| Work traceability | 58 | completed_at 23, Requirement 14, Result 12, started_at 6, base_revision 3 |
| Mailbox/thread values | 5 | invalid mailbox id 1, mailbox kind 3, thread kind 1 |

The Result-heading findings concern role notes; they do not establish that the
authoritative discuss threads lack completion events. The current O packing
diagnosis thread and role note are absent from the finding list and record the
completed phase-one scope and its evidence limits.

`check_agent_contract.sh` exits 1 on these findings. The poller's builtin WF1
calls that checker, and `eng_checkpoint_gates.json` maps `docs/agents/` changes
to WF1: a workflow including this gate cannot receive an all-pass verdict.
Invalid mailbox/thread values can also affect the corresponding task routing;
that runtime routing impact was not exercised in this review.

The findings do not themselves establish a ROS perception/planning/execution
failure. They also do not certify that chain. The historical three-box result
and 57 focused offline tests retain their original limited scopes. Full
optimization acceptance still requires the planned user review and subsequent
controlled runs, including explicitly unresolved diagnostic coverage.

## Pointers

- `docs/status/evidence/o_packing_diagnosis/20261117/contract_findings.json`
- `docs/status/evidence/o_packing_diagnosis/20261117/agent_contract.log`
- `scripts/check_agent_contract.sh`
- `scripts/poll_eng_completed.py`
- `scripts/eng_checkpoint_gates.json`
- `docs/agents/discuss/2026-11-17_1805_o-packing-diagnosis.md`
- `docs/agents/eng/2026-11-17_1939_o-packing-diagnosis.md`
- `docs/status/evidence/o_packing_diagnosis/20261117/REPORT.md`

## Verification

Recomputed all category counts from the preserved finding list. After adding
this note, `git diff --check` passed; the global contract check still reported
the same 198 findings, with no additions or removals. The retained snapshot
lists every affected file and exact missing/invalid field; global document
contract compliance remains failed.
