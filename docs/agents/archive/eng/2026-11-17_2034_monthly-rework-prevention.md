# 2026-11-17 -- Monthly rework audit and prevention

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: MONTHLY-REWORK-20261117
- subtask: AUDIT-PREVENT
- base_revision: 4aab4e739dd77794b7be42cef4aa99953e5656a6
- started_at: 2026-11-17T20:09:32+08:00
- completed_at: 2026-11-17T20:34:38+08:00

## Summary

Indexed the locally visible 2026-10-17 through 2026-11-17 history and reviewed
30 case families for recurring mechanisms. Added a scoped official-CLI control
runner, an architecture contract, project skill and discovery pointers. Product
behavior, safety policy and other workers' dirty changes were not modified.

## Requirement

User-authorized retrospective and preventative implementation under frozen plan
`d4d4617f`, `docs/plans/MONTHLY_REWORK_REVIEW_20261117.md`. Inventory counts must
reconcile, each factual family binds a primary record or exact commit, every
common root has independent cases, and new automation needs healthy/adversarial
behavioral verification. No simulation or product acceptance run is required.

## Changed

- Chinese report distinguishes leads from defects, actual restores from unknown
  rollback history, requirement changes, historical evidence limits and six
  recurring mechanisms. Preserved 1,181 commit and 1,111 document inventories,
  30-family machine ledger, 19 record snapshots and 35 related commit diffs.
- `gate_controls.py` runs one argv on declared healthy and negative inputs,
  checking verdict, exit code, named reason and declared file stability. It
  records exact case bytes/logs, rejects output overwrite and bounds timeout.
- Added `docs/architecture/validation.md`, agent/architecture index links,
  targeted Cursor rule and `.agents/skills/elfin-regression-closure/SKILL.md`.
  Existing production parity, capture and product-specific judges remain owners.

## Verification

- `python3 -m unittest discover -s scripts/validation -p 'test_*.py' -v`:
  15 test methods passed, including eight invalid-config subcases, file/symlink
  drift, timeout, false-pass/false-failure, wrong exit/rule and actual A0 CLI.
- Three retained synthetic controls through the existing `a0_verify.py` CLI:
  healthy PASS, wrong digest REJECTED with manifest-hash rule, missing input
  REJECTED; all expected nonzero/zero exits matched. Tool qualification only.
- Skill quick_validate passed; report/index links resolve; inventory counts,
  source snapshot hashes and root links checked. No historical product runs
  were repeated; no reliability, capacity or cost-saving percentage claim.
- Full task diff whitespace check passes. Initial byte-exact archive and raw
  diagnostic whitespace failures were preserved; local diff attributes keep
  those bytes untouched. The initial commit command failed to stop on the log
  whitespace check; final full-range verification corrects that process error.
- Global agent-contract check retains exactly 198 pre-existing findings, with
  no additions or removals. Every affected file/field remains listed in the
  linked original finding list and retained logs; no global compliance claim.

## Result

Pass for retrospective and offline prevention delivery. Main implementation
commit is `8d739a58daa675de154d756dbafeef4ad64f74ec`; the task thread records
the final committed verification revision. Historical execution/capacity and
long-term prevention effectiveness remain outside this result.

## Pointers

- `docs/agents/discuss/2026-11-17_2009_monthly-rework-audit.md`
- `docs/status/reviews/MONTHLY_REWORK_REVIEW_20261117.md`
- `docs/status/evidence/monthly_rework_review/20261117/manifest.json`
- `docs/status/evidence/monthly_rework_review/20261117/cases.json`
- `docs/status/evidence/monthly_rework_review/20261117/controls_tests_verified.log`
- `docs/status/evidence/monthly_rework_review/20261117/a0_controls/check_final/result.json`
- `docs/status/evidence/o_packing_diagnosis/20261117/contract_findings.json`
- `docs/architecture/validation.md`
- `.agents/skills/elfin-regression-closure/SKILL.md`
