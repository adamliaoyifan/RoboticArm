# 2026-11-29 -- Retire segmented routing

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: RETIRE-SEGMENTED-20261129
- subtask: CLEANUP
- base_revision: fdecaf3eeedf10c9d8fcb73745d8ce101af68e2e
- started_at: 2026-11-29T15:01:59+08:00
- completed_at: 2026-11-29T15:30:07+08:00

## Summary

Implemented the approved retirement in an isolated clean worktree. Removed the segmented route/graph family and exclusive campaigns, extracted shared serialization/diagnostics, retained current joint-operation and independent pickup/O diagnostics, and verified a fresh installation. Primary dirty work, frozen installations and historical evidence were preserved.

## Requirement

- Plan `7f77cebd`: remove old route without changing safety constraints or adding a new planning algorithm; fail closed at retired entries; keep strict old manifest interpretation and verify installed current consumers.

## Changed

- Branch `refactor/retire-segmented-routing-20261129`, worktree `build/agent-worktrees/retire-segmented-routing-20261129`.
- Shared `adapters/trajectory_records.py`, `motion/collision_diagnostics.py`, `motion/fk_samples.py`; removal of routing, old Atlas graph/prior/seed-chain and dependent tools.
- Manifest v2 without graphs; v1 checks retained; installed retirement metadata and checks.
- Historical independent G segmented diagnostics reject before launch; joint-operation simulation O/G and current A/B/C search modes remain.

## Verification

- Fresh production build: 17 packages, 157.55 s, no concurrent source changes; subsequent fixes rebuilt successfully, final build revision `05354042`.
- Installed regressions from `/tmp`: 844 passed, 225 explicitly gated native/controller cases skipped, zero failures.
- Installed closure: 334 checks passed. Migration behavior: 7 passed. Four shared serializer function ASTs equal the baseline exactly. No surviving direct imports of deleted modules/scripts.
- Earlier failed attempts preserved with corrections documented. No simulation/hardware/native-live gate executed; performance and capacity remain not_evaluated.

## Result

- pass at `2fe09cd4`; worktree clean. Later commits after build revision change only root replay tools and documentation.

## Pointers

- `docs/agents/discuss/2026-11-29_1501_retire-segmented-routing.md`
- `build/agent-worktrees/retire-segmented-routing-20261129/docs/status/RETIRE_SEGMENTED_ROUTING_20261129.md`
- `docs/status/evidence/retire_segmented_routing/20261129/summary.json`
- `docs/status/evidence/retire_segmented_routing/20261129/inventory.json`
- `docs/status/evidence/retire_segmented_routing/20261129/install_check02.json`
