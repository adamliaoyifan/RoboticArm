# 2026-09-15 -- PF-R7 G4 leftover 5/5 occupancy is not t_steady

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- generation: 4
- plan_revision: b339cf9aaa07b996f86eacb24db73021e3a66841
- revision: b48a8ec305cb6f8ce43e33cc0273cf771ea56413

## Summary

The first G4 live campaign on `b48a8ec` stopped on attempt 2. Attempt 1 `carryon_00` was `eligible_pass` with a real support fill from count 0. Attempt 2 `standard_00` was `eligible_fail` at `full3d_rate 0.903`. Dump health is complete and replayable. C2 had no RSS/lag samples because the campaign died at ~35 s; that is not the stop reason.

PF-R10 `epoch_carry()` leaves the support filter occupied. Standard dump row 1 is `pca_source=empty`, `support_sample_admitted=false`, `DETECT_SUPPORT_STAMP_MISMATCH`, and leftover `support_window_count=5`. Occupancy alone must not choose `t_steady`. The first readiness-eligible row is stamp 45.937 (`measure`, admitted, count 5). The empty/mismatch prefix is transition. Do not change 0.95 or 0.20. Do not change production support. Do not rerun live until this scoring hole is closed.

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_b48a8ec305cb6f8ce43e33cc0273cf771ea56413/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_b48a8ec305cb6f8ce43e33cc0273cf771ea56413/live/attempts.jsonl`
- dump `.../live/dumps/trial_02_ok_ok_pickup_box_0002_standard/scores.jsonl`

## Result

- first G4 live: fail (historical scored `eligible_fail`; generation 4 remains open)
- diagnosis complete

## Pointers

- `docs/agents/discuss/2026-09-15_1018_pf-r7-generation4-steady-window.md`
- `docs/plans/pf_r7_generation4_steady_window_acceptance.md`
