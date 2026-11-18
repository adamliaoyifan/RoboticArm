# 2026-11-19 -- Qualification prerequisites and observable timing

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FINAL-QUALIFICATION-REPAIR
- base_revision: bf187624d7ab5ce5ab64c765e9ef27928063687f
- started_at: 2026-11-19T00:07:27+08:00
- completed_at: 2026-11-19T01:09:12+08:00

## Summary

Archived and removed unreachable install backups, repaired the test note and real hardware dependency, bounded URDF reads without changing controller gain, and made request/box/campaign timing and capture observable. Engineering gates pass within scope; global frame migration remains incomplete. Product qualification is delegated separately after freezing.

## Verification

15 packages build;273 installation checks;557 offline parents/153 subtests;181 frame parents/548 subtests;50 geometry cases;50 native motion,7 frozen observation,11 O-native;9 URDF controls. One healthy actual startup after preserving and fixing the first metrics capture failure. Exact commands and failed attempts are in evidence.

## Requirement

Implement the approved qualification prerequisite plan, preserve original dirty inputs and historical verdicts, and freeze verified engineering bytes before read-only Claude evaluation.

## Result

Engineering scoped gates passed; repair3866a2f7 and evidence/preventionecf5dad0 committed; build06 and273-check installation pass. Frame runtime adoption27 remains not_evaluated; whole-project migration is incomplete.

## Pointers

- docs/plans/FINAL_QUALIFICATION_20261119.md
- docs/status/evidence/final_qualification/20261119/engineering/REPORT.md
- docs/status/evidence/final_qualification/20261119/engineering/summary.json
- docs/agents/discuss/2026-11-19_0007_final-qualification-repair-g2.md
