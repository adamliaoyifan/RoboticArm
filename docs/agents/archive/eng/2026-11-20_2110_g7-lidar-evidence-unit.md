# 2026-11-20 -- G7 LiDAR evidence unit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implemented the independent offline LiDAR capture-evidence CLI and actual
CDR/sqlite controls under the root's claimed G7-REPAIR implementation. Exact
raw/settled/masked acquisition identities join sensor-specific integrated
receipts and usable observed-only native pages. The report measures full active
columns, blocked vertical runs and actual native request counts/timing, with
missing samples remaining not_evaluated. Root owns integration/commit/lifecycle.

## Verification

- Focused official CLI pytest cases: 22 passed.
- Archived shared gate-controls matrix: 22/22 passed through actual CLI.
- Archived g6 rejudgment: expected not_evaluated exit 1; real missing LiDAR stays missing.
- No live simulation, build, commit, mailbox mutation or product policy change.

## Pointers

- `docs/plans/G7_LIDAR_CAPTURE_REPAIR_20261120.md`
- `docs/agents/discuss/2026-11-20_2009_g7-lidar-capture-repair.md`
- `scripts/production/lidar_evidence.py`
- `scripts/production/lidar_evidence.md`
- `scripts/production/test_lidar_evidence.py`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/lidar/VERIFICATION.md`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/lidar/controls_final/result.json`
