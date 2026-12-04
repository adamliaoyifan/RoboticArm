# 2026-11-02 -- OCC integration and master history audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only Git/content audit at master fd84b8b5. Self-developed OCC implementation is not integrated into this master: none of the inspected OCC engineering branch tips are ancestors, and master lacks occupancy_map_store.py and the occ_query test chain present on agent/eng/occ-query-opt (a34472d0). Branch ancestry alone would not exclude squash/cherry-pick; the missing core files corroborate the finding. Existing legacy occupancy functionality is not equivalent to the new implementation.

Local origin/master is 763361d3 (2026-09-22); no network refresh performed. Its range to master contains 326 commits: 166 non-merge docs/rules-only, 153 other non-merge, 7 merges; first-parent count 130. Latest 50 graph commits contain 48 docs/rules-only commits. These counts describe cached refs, not verified remote publication state.

The master-side latest freespace implementation thread is open; the dirty working copy reports generation-2 completion at ca28c885 with offline/rehearsal results. This is an owner report, not independently reproduced final scored acceptance or merge evidence. The self-developed query g8 review still requests adjudication of residual distance_256 tails.

## Findings

- Coordination commits dominate recent history. Preserve task generations and evidence, but batch related mailbox/role-note/ledger changes in future commits.
- 6cced2d7 has a docs/COST-CORE closure title but changes 18 files including luggage models, deployment YAML, and a binary atlas. Mixed scope and misleading title weaken review/revert reliability.
- b1de4cb9 is a very broad ST09 merge (1359 files, 431762 additions). Size alone does not prove a defect; it raises integration review and rollback cost.
- OCC query branch differs from master across 639 src files; its branch-only history includes hundreds of commits. Do not blindly merge or squash that entire branch as an OCC-only change. Inventory prerequisites and unrelated changes first.
- Primary workspace contains staged placement code and unrelated dirty documentation. No reset, rebase, merge, stash, or commit performed by this audit.

## Recommendation

Prefer preserving existing shared master history and using first-parent/path-filtered views. For future OCC integration, assemble a clean integration branch from pinned master, explicitly account for dependencies, and squash by independently testable/revertible units (contracts/core, query serving, integration wiring, acceptance tools/documentation as appropriate). Keep original branch/tag refs and original-to-new revision mapping for evidence that pins hashes; run acceptance against the resulting integrated tree.

If a compact publication branch is desired, create it separately from a verified target baseline, preserve archival refs, and verify final tree equivalence. Rewriting existing master requires a coordinated migration of active branches/worktrees and evidence references; being ahead of cached origin/master does not make that rewrite safe. No history rewrite is authorized or executed in this audit.

## Pointers

- master fd84b8b5
- origin/master 763361d3
- agent/eng/occ-query-opt a34472d0
- 6cced2d7
- b1de4cb9
- docs/agents/discuss/2026-10-31_0956_occ-query-opt-g8.md
- docs/agents/discuss/2026-11-02_1113_occ-freespace-implementation-g2.md

## Follow-up -- worktree locations and sequencing

Verified `git worktree list` and tracked/untracked status: self-developed grid query optimization branch `agent/eng/occ-query-opt` is checked out clean at `/tmp/elfin-occ-grid-acceptance-claude-g6`, HEAD a34472d0. This is a development/diagnostic branch, not an established master-ready compact integration branch. Its recent commits include GC diagnostic experiments. Separate latest unified freespace implementation `agent/eng/occ-freespace-impl-g2` is clean at `/tmp/elfin-occ-freespace-impl-g2`, HEAD 1181a52e; its thread reports implementation revision ca28c885, followed by an evidence commit. These delivery lines must not be conflated.

Recommended order: inventory desired deliverables and dependencies now; freeze original refs and dirty-work ownership; prepare a clean master-based integration worktree; select and compact changes before each feature lands; run the agreed integration gates on that resulting tree; merge only ready units, and keep production enabling subject to its own acceptance. Do not wait for all unfinished work to merge, or merge abandoned/superseded branches for completeness. A later compact publication branch remains optional; rewriting shared master is not a required final cleanup step. This follow-up is operational guidance, not a dispatched acceptance plan or an executed integration.
