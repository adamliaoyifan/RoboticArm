# 2026-12-08 -- Placement region membership index

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PLACEMENT-REGION-INDEX-20261208
- subtask: IMPLEMENT
- depends_on: none
- revision: b787b622ee4f68711fd68c74c48a0c204cabf88d
- generation: 1
- plan_revision: user-region-grouping-20261208
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-12-08 16:45 -- codex/gpt-6

User authorized pregrouping measured placement regions to eliminate repeated whole-layer filtering. Preserve layer separation, exact members and insertion order, progressive coverage order, frontier geometry, scheduling and budgets. Build groups once per frozen preparation, reuse in coverage, frontier and initial regional streams. Do not implement memory ownership redesign or change improvement policy. Work in isolated worktree; primary has unrelated dirty changes.

Acceptance: empty/multiple regions and layers produce identical member and progressive orders to legacy filter; region classification once per input during indexing and zero additional classifier calls on repeated group lookup. Existing controlled preparation coverage/admission tests pass, including cancellation/native quota behavior. Compare deterministic prepare selected native candidates against pre-change implementation. Install Python package into isolated prefix and verify import origin; no simulation or end-to-end latency claim. Record measured synthetic classification counts and timing separately from production. Preserve failure logs. Commit only task-owned files and apply owned patch to primary if still clean at those paths.

## Open

- Implement, verify, document, commit stable region membership reuse.
## Post -- reviews/codex -- 2026-12-08 16:46 -- codex/gpt-6

Implement stable per-layer region index per acceptance in thread; no policy or safety changes.

## Open

- Implement stable per-layer region index per acceptance in thread; no policy or safety changes.

## Claim -- eng/codex -- 2026-12-08 16:46 -- codex/gpt-6

- started_at: 2026-12-08T16:46:18+08:00
- claimed_generation: 1
- claimed_plan_revision: user-region-grouping-20261208
- claimed_dependencies: none

## Result -- eng/codex -- 2026-12-08 16:56 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-12-08T16:56:19+08:00
- revision: d6682e03f46b8f6671b51aaf04df5f248f8c5fa0
- tests: 56 installed tests; two identical-frozen-input preparation comparisons; synthetic membership count and order control
- summary: Stable per-layer region grouping reused across coverage, frontier and streams; main source committed, isolated Python install verified; runtime default install unchanged; no live speed claim.
- evidence: docs/status/evidence/placement_region_index/20261208
- evidence: docs/status/PLACEMENT_REGION_INDEX_20261208.md

