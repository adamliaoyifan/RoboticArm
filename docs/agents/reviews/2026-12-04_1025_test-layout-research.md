# 2026-12-04 -- Test and worktree layout research

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Completed user-requested read-only research; no deletion, move, test/config mutation, build, ROS launch or runtime tests. Inventoried 16 worktrees, 1331 test/script paths and 1463 content variants. Listed 158 primary-workspace paths absent from master: 86 tests and 72 experiment scripts/helpers. These are conditional review candidates, not blanket deletion authorization. Four mixed/shared test boundaries have explicit preserve/split decisions. Current master 780 Python test paths are all covered; 18093 file observations remained byte-equivalent under the collector text hashing rule. Existing tracked dirty entry count stayed 3175.

Worktree, artifact directory, path reference, fixture/helper and individual test/source dependency catalogs accompany the report. Missing dynamic consumer/equivalence evidence is explicit and defaults to preserve. Build standardization should reuse master workspace_layout resolver, with real rebuilds and installed-entry verification before old-prefix retirement. Existing open/blocked campaign records preclude assuming blanket branch closure.

## Pointers

- `docs/status/evidence/2026-12-04-test-layout-research/REPORT.md`
- `docs/status/evidence/2026-12-04-test-layout-research/CANDIDATES.md`
- `docs/status/evidence/2026-12-04-test-layout-research/WORKTREES.md`
- `docs/status/evidence/2026-12-04-test-layout-research/verification.json`
