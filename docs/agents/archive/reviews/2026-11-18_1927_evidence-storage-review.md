# 2026-11-18 -- Evidence storage and retention review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed the cleanup ledger, current allocated size and two source-archive producers.
Current evidence allocation was 39.58 GiB; both deletion ledgers total 70.85 GiB
of logical bytes across 3,545 paths, all currently absent. Historical Markdown
round subtotals do not reconcile; physical reclaimed bytes were not remeasured.

Retained the user's hardlink + generation input bundle + closeout archive decision.
User selected 14 days after closure for raw data from experiments with no unresolved
issues; active campaigns and unresolved failures remain protected. Proposed
implementation details are recorded for discussion, not dispatched or implemented.

## Findings

- Existing T0–T3 rules already require bounded captures and retention budgets;
  enforce them in collectors and closeout rather than adding another protocol.
- Hardlinked inputs must stop changing; regular read paths stay available, but
  shared inode writes and metadata changes affect every linked path.
- A suffix-wide fourth deletion pass can remove necessary judge ledgers:
  `scripts/occ_compat/ledger.py` consumes `events.jsonl` directly.
- Record current replay capability separately from original manifests after raw
  retirement; preserved summaries alone cannot restore deleted replay inputs.
- No deletion, deduplication, runtime change, simulation, subagent work or task
  dispatch occurred. Duplicate ratio, proposed savings and replay behavior remain
  `not_evaluated` in this review.

## Pointers

- `docs/status/evidence/evidence_storage_review/20261118/REVIEW.md`
- `docs/status/evidence/evidence_storage_review/20261118/snapshot.json`
- `docs/status/evidence/evidence_storage_review/20261118/git-status.porcelain-z`
- `docs/status/evidence/CLEANUP_20261118.md`
- `.cursor/rules/debug-evidence.mdc`
- `docs/architecture/validation.md`
