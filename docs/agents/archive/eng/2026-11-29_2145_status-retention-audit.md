# 2026-11-29 -- docs/status retention audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Audited394GiB status tree without deleting data. Six superseded successful sensor_window directories total31.10GiB; retirement would lose raw sensor replay, so exact candidates and consequences are recorded. Preserve current trajectory inputs/failures. Found and verified previously overlooked a26af099 default-profile single/three-box claude_live successes; these do not certify1200s experiments.

## Pointers

- docs/status/evidence/status_retention_audit/20261129/REPORT.md
- docs/status/evidence/status_retention_audit/20261129/deletion_candidates.json
- docs/status/evidence/residual_module_cleanup/20261129/claude_live/REPORT.md
