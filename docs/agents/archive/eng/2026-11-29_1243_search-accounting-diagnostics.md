# 2026-11-29 -- Search accounting diagnostics

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: SEARCH-ACCOUNTING-20261129
- subtask: DIAGNOSE
- base_revision: 8e34ab32b9f22d95915218072707fdb0987fcf80
- started_at: 2026-11-29T12:34:06+08:00
- completed_at: 2026-11-29T12:43:45+08:00

## Summary

Added bounded per-root accounting diagnostics and profiled hash-checked captured-data graphs. At the last work result, partial reconstructed graph scan median grows from 15 ms (64 results) to 176 ms (599). Results and trace dominate CPU traversal. Final candidate accounting grows after search and is reported separately. No cross-request leak or exact historical 145.937 s attribution is claimed. Simulation/capacity campaign remains paused.

## Requirement

Implement frozen diagnostic plan f5d56048; retain byte traversal semantics and resource checks; bounded telemetry; installed-overlay regressions; three repetitions per checkpoint; explicit reconstruction limitations.

## Changed

- Isolated branch `diag/search-accounting-20261129`, worktree `build/agent-worktrees/search-accounting-20261129`.
- memory_accounting.py, search_session.py, focused tests, package README, captured-data profiling script.

## Verification

- Installed-overlay `python3 -m pytest -q -o addopts="" --confcutdir=<evidence>/tests` on test_search_accounting.py, test_search_session.py, test_search_schedule.py, test_search_incumbent.py and test_joint_search.py: 61 passed; exact environment/procedure in REPORT.md.
- `profile_retained_accounting.py --run <single_C_10ms> --output <evidence>/probe02`: seven checkpoints, three repetitions each; 21 paired byte totals identical, boundary hashes verified. cProfile and root-removal evidence retained.
- `record_example.py`: imported diagnostic modules from installed overlay, cache hit recorded with one actual producer call; hashes in record_example.json.
- `git diff --cached --check`: pass before commit.
- Complete ROS installation/live acceptance: not run; frozen live artifact untouched.

## Result

pass at fdecaf3eeedf10c9d8fcb73745d8ce101af68e2e for diagnosis/logging scope. Optimization and cross-request/native heap lifetime remain not_evaluated.

## Pointers

- docs/status/evidence/search_accounting_diagnostics/20261129/REPORT.md
- docs/agents/discuss/2026-11-29_1233_search-accounting-diagnostics.md
- build/agent-worktrees/search-accounting-20261129/docs/plans/SEARCH_ACCOUNTING_DIAGNOSTICS_20261129.md
