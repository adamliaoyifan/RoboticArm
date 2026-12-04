# 2026-12-02 -- Canonical defaults merged into master

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: DEFAULT-PROMOTION-20261202
- subtask: MERGE
- base_revision: f53148d4
- started_at: 2026-12-02T23:08:02+08:00
- completed_at: 2026-12-02T23:14:56+08:00

## Summary

User-authorized Observer/canonical OCC and EIT* ordered plus shortcut/TOTG defaults committed and fast-forwarded into local master b7c36f73. No remote push.

## Requirement

Plan 24b5e768: promote explicit default profile and observed-only CLI initialization; installed behavior/import checks; clean master fast-forward with backup. No new simulation acceptance claim.

## Changed

- 9d037532: profile, two CLI defaults, launch selection controls and nearby docs.
- c079d943: receipt subscription test fixture repair.
- b7c36f73: final evidence report.

## Verification

- Build02 passed, unchanged inputs; 200 installed controls, 368 install checks; 190 installed product imports with zero source leaks.
- Both real CLI parser defaults observed-only, explicit legacy option retained.
- Failed fixture/collection attempts retained in behavior01–04; behavior05 passes.
- Master had zero unique commits; backup/master-before-canonical-defaults-20261202 points to 281104a3. Clean master worktree ff-only merge and exact tree equality verified.

## Result

- pass for configuration and local integration at b7c36f73d65a0e4ec49f8a6ad634a89f1be80cbf.
- No new single/three-box run, capacity, reliability or combined speed claim. Prior ownership live failure remains historical.

## Pointers

- docs/agents/discuss/2026-12-02_2307_canonical-default-promotion.md
- build/agent-worktrees/joint-packing-baseline-20261128/docs/status/DEFAULT_PROMOTION_20261202.md
- docs/status/evidence/default_promotion/20261202/merge.json
