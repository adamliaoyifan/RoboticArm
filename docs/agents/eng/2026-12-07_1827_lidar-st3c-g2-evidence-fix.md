# 2026-12-07 -- ST-3C generation 2 evidence verdict correction

- role: eng
- agent: codex
- model: gpt-6-astra
- cli: codex
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3C
- base_revision: b3f742fd04a0043ff59a9df0fdd1f31eb1606335
- started_at: 2026-12-07T18:26:03+08:00
- completed_at: 2026-12-07T18:27:00+08:00

## Summary

Direct evidence now uses the legacy witness aggregation rule: unmatched receipts
remain diagnostic counts when valid witnesses exist. Hard per-receipt checks are
unchanged. Missing launch.json reaches the archived-map configuration check and
returns not_evaluated instead of FAIL.

## Requirement

Q-20261207-6, ST-3C generation 2 only. Fix the two reviewer findings and add
behavioral regression controls; leave approved launch/composition code untouched.

## Changed

- scripts/production/lidar_evidence.py: remove blanket unmatched-reason promotion;
  guard optional launch manifest read.
- scripts/production/test_lidar_evidence.py: one valid witness with out-of-ULD and
  post-snapshot receipts; missing-manifest control.

## Verification

Both new controls failed before the fix, demonstrating the reported mechanisms.
After the fix all 57 tests in test_lidar_evidence.py passed in 9.83 s, including
existing legacy/direct controls. The mixed fixture yields PASS, samples=1, and
one count each for NO_ADMITTED_IN_DOMAIN_LIDAR_EVIDENCE and
NO_USABLE_MAP_MATCHING_LIDAR_RECEIPT. Missing launch.json yields not_evaluated with
NO_ARCHIVED_MAP_CONFIGURATION. No live run or performance claim.

Command: source scripts/setup/env.sh, then
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q scripts/production/test_lidar_evidence.py.
Base revision above, three tracked dirty files during testing (judge, tests and
claim thread); role note added afterward. One before-fix reproduction and one
full after-fix suite; all tests must pass. Logs retained under the evidence path.
git diff --check passed.

Global contract check still reports 10 pre-existing issues in untouched files:
- docs/agents/eng/2026-11-27_1706_capacity-geometry-integration.md: missing valid status.
- docs/agents/eng/2026-12-02_0040_optimizer-budget-progress.md: missing valid status and completed_at.
- docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md: missing role, status, agent, model, cli and Summary.
- docs/agents/discuss/2026-12-01_1700-placement-efficiency.md: invalid filename convention.

## Result

Requested repairs and targeted verification pass. Exact implementation revision
is recorded in the authoritative thread by agent_complete.sh after commit.
Independent TEST-3C remains the reviewer's next dispatch.

## Pointers

- docs/agents/discuss/2026-12-07_1825_lidar-stage3-st3c-evidence-fix-g2.md
- docs/status/evidence/lidar_stage3/st3c_g2_sanity/
