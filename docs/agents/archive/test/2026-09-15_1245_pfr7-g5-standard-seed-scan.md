# 2026-09-15 -- PF-R7 G5 standard-seed scan

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- generation: 5
- plan_revision: 4bfc283aa26c612119bc40ae05ed67f73cdaec49
- revision: 5f432ac8796fa5cc86c67dfa8d21191cb0c6e9c7
- started_at: 2026-09-15T11:53:59+08:00
- completed_at: n/a

## Summary

Standard-seed scan found six `proposal_available` seeds: `00/01/02` (G4 import), `06/07` (replayable G5 dumps), `09` (live scan). `08` is `known_detector_miss_valid`. Live matrix keeps G4 carryon/large. First `e103997` scan of `06` was a false `evidence_invalid` (short window); classifier repaired. A later CLIP auto-install hung the slot and was stopped. Scan pass on `5f432ac`. Live pending.

## Requirement

Scan from `standard_06` after importing G4 `00-05` until six detector-available standard seeds exist.

## Commands

- `/tmp/pfr7_g5/scripts/pf_r7_generation5_live.sh scan` with `SCAN_START=standard_08` and imported `00-07`.

## Verification

- `scan_verdict.json` outcome `pass`, reason `six_proposal_available`, residuals 0
- available: `standard_00,01,02,06,07,09`
- `standard_08`: `known_detector_miss_valid`
- live matrix standard length 6; carryon/large length 16

## Result

- scan pass
- live pending exclusive simulator slot

## Pointers

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g5/rev_5f432ac8796fa5cc86c67dfa8d21191cb0c6e9c7/scan/scan_verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g5/rev_afe851efa1df14c4acedeacabd0f609d4e5b4d48/scan/scan_verdict.json`
- `docs/plans/pf_r7_generation5_standard_seed_scan.md`
