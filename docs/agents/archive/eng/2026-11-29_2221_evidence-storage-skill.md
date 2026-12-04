# 2026-11-29 -- Compact evidence storage skill

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: EVIDENCE-STORAGE-20261129
- subtask: SKILL
- base_revision: 43666ad35
- started_at: 2026-11-29T22:13:04+08:00
- completed_at: 2026-11-29T22:21:27.865538+08:00

## Summary

Created and deployed a compact collection/archive/restore skill. Existing data compression belongs to another agent and was not touched.

## Requirement

Prefer small replayable evidence, document MCAP compatibility, and verify lossless archiving/restoration using new synthetic fixtures only. No production collector change or historical deletion.

## Changed

- `.agents/skills/elfin-evidence-storage/`: skill, MCAP candidate profile, compatibility reference and non-destructive archive helper.
- `docs/agents/INDEX.md`: discoverable entry.
- `tests/test_evidence_storage_archive.py`: explicit CLI controls.

## Verification

- `bash -c 'source /opt/ros/humble/setup.bash; /usr/bin/python3 tests/test_evidence_storage_archive.py --evidence-dir /home/adamliao/work/elfin_humble_ws/docs/status/evidence/evidence_storage_skill/20261129/controls03'`: 11/11 pass, 20 synthetic ROS messages equivalent after restoration.
- `python3 /home/adamliao/.codex/skills/.system/skill-creator/scripts/quick_validate.py .agents/skills/elfin-evidence-storage`: pass.
- Primary skill source hashes match isolated implementation; `identity.json` retained.
- MCAP snapshot/live integration: not evaluated, plugin absent and SQL-specific auditors unchanged.

## Result

- pass at `33b3cb872f20a3e11404aa09e5c77b1a3366d6d6`. Local branch `feat/evidence-storage-skill-20261129`, no push. No existing recordings compressed or deleted.

## Pointers

- `docs/agents/discuss/2026-11-29_2212_evidence-storage-skill.md`
- `docs/status/evidence/evidence_storage_skill/20261129/REPORT.md`
- `build/agent-worktrees/evidence-storage-skill-20261129/docs/plans/EVIDENCE_STORAGE_SKILL_20261129.md`
