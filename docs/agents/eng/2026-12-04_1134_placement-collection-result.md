# 2026-12-04 -- Placement collection result

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PLACEMENT-COLLECTION-20261203
- subtask: COLLECT
- base_revision: 3460810f7d733bd5579f2579a350bd10c87cf932
- started_at: 2026-12-04T08:59:48+08:00
- completed_at: n/a

## Summary

Bounded collection finished; full acceptance blocked. One five-box diagnostic completed 5/5; no retry, no remaining owned sim. Historical and new evidence remain separate.

## Requirement

Approved plan 6edf95e4: recover archives, collect T01–T28/C01–C27 and common contract; only one shared five-box run. Complete field AND gate has not passed.

## Changed

- Diagnostic/recovery commits fe634c5d, 8de8f271, 88f271ec; final report 980fa4e3.
- No geometry, ranking, motion budgets or stop policy change. Primary shared worktree not staged/reset.

## Verification

- Installed controls07: 102 pass; score_controls03: 4 pass; geometry_controls01: 1 pass; capture_controls04: 10 pass. C++ observer check passes. Full named 10/8 parity classes remain partial.
- placement_connection_matrix.py: 264/264 finite cold-process cells; 118 independent path validations.
- simulation.py frozen 88f271ec: BOX_LIMIT_REACHED, 5/5 complete; teardown exit0, residuals empty.
- preparation_replay_inputs.py + build_fixture: 5/5 new fixtures assembled; 673/673 payload hashes match.
- audit_release_windows.py / decode_sensor_windows.py: 5/5 timestamp windows; 60 representative decodes, TF lookup errors0.
- score_certificates.py: 80/80 historical search scores/comparisons match.
- finalize_coverage.py: 55 unique KR rows, cohort IDs, denominators and evidence hashes.
- Not run: historical 10 D /6 G cells, missing exact measured suction capture. No substitute inputs used.

## Result

Blocked complete acceptance: immutable historical inputs missing, full generator lineage/IPC/physical gap qualification incomplete, source recorder CPU 8.10% exceeds 5% contract. This live run is diagnostic-only. See report and explicit remaining fields; do not dispatch another scored run under this generation.

## Pointers

- docs/agents/discuss/2026-12-04_0859_placement-collection-completion.md
- build/agent-worktrees/placement-policy-priority-20261203/docs/status/PLACEMENT_COLLECTION_EXECUTION_20261204.md
- docs/status/evidence/placement_decision_collection/complete_20261204/delivery_manifest.json
- docs/status/evidence/placement_decision_collection/complete_20261204/gap_closure.csv
- docs/status/evidence/placement_decision_collection/complete_20261204/common_contract_audit.json
