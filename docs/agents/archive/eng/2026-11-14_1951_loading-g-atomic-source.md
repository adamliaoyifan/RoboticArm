# 2026-11-14 — Atomic G source binding

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-ATOMIC-SOURCE
- base_revision: 2a11274142ac4d55e1c1ef492a8cc7f50b3cb06b
- started_at: 2026-11-14T19:51:50+08:00
- completed_at: 2026-11-14T19:56:33.398077+08:00

## Summary

Atomic query/source acquisition eliminates reproduced qualification race while
retaining source identity and stale-token refusal.

## Requirement

Generation1 repair following G-FULL-MODEL generation1 failure before release.

## Changed

Store owns atomic open/qualify; typed query service uses bound source after read;
behavioral interleaving/cleanup tests and normative cargo-grid contract updated.

## Verification

Source02/installed01 each510tests+22subtests pass. Controlled writer event trace
proves exclusion during binding and release before summary. Exact recorded
CURRENT request succeeds in reproduced interleaving. Build80 stable; installed
runtime byte identical. Source01 mistaken revision-as-count test failure retained.

## Result

PASS at 0cb162490bff651b2d68572f33522f1336e9f84c, component only. Full-model G rerun still required.

## Pointers

- docs/plans/LOADING_G_ATOMIC_SOURCE_20261114.md
- docs/agents/discuss/2026-11-14_1951_loading-g-atomic-source.md
- docs/status/evidence/loading_tolerance_go/20261114/g_atomic_source/REPORT.md
