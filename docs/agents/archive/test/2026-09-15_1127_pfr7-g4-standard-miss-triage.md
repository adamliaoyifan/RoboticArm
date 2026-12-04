# 2026-09-15 -- PF-R7 G4 standard-seed miss triage

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- generation: 4
- plan_revision: b339cf9aaa07b996f86eacb24db73021e3a66841
- revision: c086a396b974311ce40a6f8a3ab26dc14e9341f2

## Summary

Second G4 live on `c086a39` is `inconclusive/perception_availability_blocked`, not pass and not `eligible_fail`. Offline triage of the six standard seeds: `standard_00/01/02` are `proposal_available`; `standard_03/04/05` all satisfy the generation-3/4 `known_detector_miss` conjuncts. No classifier or evidence defect. Production 0.20 / 0.95 and the G4 support-ready 8.000 s window are unchanged. No further live until reviews chooses generation-5 acceptance or a detector-only standard-seed sweep.

## Commands

Offline only. Inspected `attempts.jsonl`, `miss_ledger.jsonl`, each standard `attempt_manifest.json`, dump `trial.json` / `manifest.json` / `early|mid|late/meta.json` / `scores.jsonl`, and `quarantine_frames.jsonl`. Did not launch Gazebo.

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_c086a396b974311ce40a6f8a3ab26dc14e9341f2/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_c086a396b974311ce40a6f8a3ab26dc14e9341f2/live/standard_seed_triage.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_c086a396b974311ce40a6f8a3ab26dc14e9341f2/live/miss_ledger.jsonl`

## Result

- campaign: inconclusive (same-size exclusion budget on standard)
- `standard_00`, `standard_01`, `standard_02`: `proposal_available`
- `standard_03`, `standard_04`, `standard_05`: `known_detector_miss_valid`
- next live: not authorized

## Pointers

- `docs/agents/discuss/2026-09-15_1018_pf-r7-generation4-steady-window.md`
- `docs/plans/pf_r7_generation4_steady_window_acceptance.md`
