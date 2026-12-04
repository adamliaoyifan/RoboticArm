# 2026-11-14 — G pinned-generation retention

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-PINNED-RETENTION
- base_revision: 0cb162490bff651b2d68572f33522f1336e9f84c
- started_at: 2026-11-14T20:13:52+08:00
- completed_at: 2026-11-14T20:28:14.014494+08:00

## Summary

Live leases preserve G generations across continuous updates within unchanged bounds.

## Requirement

Generation1 repairs full-model02 premature page expiry; no timeout/buffer increase.

## Changed

Focused retention/accounting helper, registry pin/prune lifecycle, native page
reason diagnostics, obsolete policy tests updated, new behavioral/full-volume cases.

## Verification

Source02/installed01 each558tests+22subtests pass;1cm/2cm native full capture after
2writes byte-exact, actual token clock, zero sessions. TTL/memory/reset/identity/
source checks and1000transaction concurrency pass. Build81 stable/runtime matches.
Source01 obsolete2generation surface test failure retained. RSS and query budgets
reported separately; no ROS network latency or full-model success claim.

## Result

PASS at f0629629893f3d4a67121f190e696daec13b208b. Requires G-FULL-MODEL generation3, parent still active.

## Pointers

- docs/plans/LOADING_G_PINNED_RETENTION_20261114.md
- docs/agents/discuss/2026-11-14_2011_loading-g-pinned-retention.md
- docs/status/evidence/loading_tolerance_go/20261114/g_pinned_retention/REPORT.md
