# 2026-11-13 -- Runtime pickup view evidence

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-EVIDENCE
- base_revision: 4fcdedbddfe38a8c36699c9ff5c445079b183c47
- generation: 1
- plan_revision: 4fcdedbddfe38a8c36699c9ff5c445079b183c47

## Summary

Implemented and committed exact-acquisition runtime camera evidence atb412ed64,
with optional byte retention separate from ordinary quality. Captured a real
constructed failure of camera-only conflict isolation and fixed it without
changing quality/geometry acceptance. The previous goal turn was progress
(4fcdedbd and triggered diagnostics/native evidence); this turn adds source-bound
runtime transport and its measured conformance. Full S2 and the goal remain open.

## Verification

129 focused/generated/actual-ROS tests and25 actual native preparation tests
pass, source drift empty;30 view and489 native boundary hashes exact. Workers
terminal and all three native exits0. Final build10 and198 installed checks pass.
Initial failures/reproduction/source archives are preserved. No simulator started,
no generic perception tuning, no observation motions or loaded replanning added.
Local plan SHA2564bfd9067397c1871b1785bf54fd7a246ed1075cbad7f5d1a0e2564386ffa8bd0.

## Pointers

- docs/agents/discuss/2026-11-13_1606_loading-s2-view-evidence.md
- docs/plans/LOADING_TOLERANCE_S2_VIEW_EVIDENCE_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_EVIDENCE_REPORT.md
- docs/plans/LOADING_TOLERANCE_S2_ACTIVE_VIEW_REFINEMENT_20261113.md
