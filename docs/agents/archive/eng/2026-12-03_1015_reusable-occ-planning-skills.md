# 2026-12-03 -- Reusable OCC and planning skills

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Created three user-requested skills under the primary workspace `.agents/skills`, with discovery symlinks in `/home/adamliao/.codex/skills`. Applied the system skill-creator guidance. Each has a focused entrypoint, UI metadata and an optional historical-case reference. Existing evidence-storage and regression-closure skills remain unchanged.

OCC skill covers sensor facts versus cargo authority versus collision scenes, per-phase uncertainty, post-release consumers and simulation/hardware lifecycle boundaries. Planning skill covers actual versus unattempted work, local/global budgets, distinct quotas, timing attribution and memory ownership. Optimizer skill covers original curve semantics, model equivalence, initial-curve validity, collocation gaps, solver diagnostics and separate adoption/authorization outcomes.

Validation: all three passed skill-creator quick_validate; all relative Markdown links resolve; discovery symlinks resolve to the single project-owned copy. Reviewed applicability against canonical post-release refusal, first-certificate versus slot exhaustion, retained request memory, convex-model anchor conflict and native-certified-but-not-adopted cases. This was a content review, not an independent agent evaluation or product/live regression. Historical numbers are examples only; source/case identity must be re-established. No executable helpers, runtime changes or automatic live actions were added. Skills remain local under the existing ignored skill tree; no publication or remote push performed.

## Pointers

- `.agents/skills/elfin-occ-consistency/SKILL.md`
- `.agents/skills/elfin-planning-diagnostics/SKILL.md`
- `.agents/skills/elfin-trajectory-optimizer/SKILL.md`
- `/home/adamliao/.codex/skills/.system/skill-creator/SKILL.md`
