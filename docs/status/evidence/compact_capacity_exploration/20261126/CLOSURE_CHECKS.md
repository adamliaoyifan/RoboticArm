# G7 closure checks

Frozen product/install verification passed7579/7579; isolated source tree clean.
Official capacity report exited0; all five cases have complete timing,capture,
reference evidence and zero residuals. Official stop_sim reports no stack.
Both existing capacity followup/expiry timers are inactive; none was created.
The151-item closure_manifest_g7.sha256 binds final measurement artifacts.

The current task's thread/role-note diff check passes. Whole-worktree
`git diff --check` exits2 on these seven pre-existing EOF blank lines:

- docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md:78
- docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md:87
- docs/agents/discuss/2026-11-20_1443_g4-repair-acceptance-claude-g5.md:45
- docs/agents/discuss/2026-11-21_0011_g9-view-provenance-claude.md:44
- docs/agents/discuss/2026-11-21_1204_g10-local-check-claude.md:44
- docs/agents/discuss/2026-11-21_1831_g11-candidate-coverage-claude.md:45
- docs/agents/discuss/2026-11-25_2143_capacity-role-aligned-live-claude.md:48

All seven file SHA256 values equal initial_state.json's pre-task dirty-file
identities. Their existing changes were preserved.

`scripts/check_agent_contract.sh` exits1 with6 issues in
docs/agents/eng/2026-11-26_0756_capacity-timing-protocol.md:
missing role:eng,status:done|open,agent,model,cli,and `## Summary`.
Its bytes equal the initial9ed67b01 commit. This task did not modify that note.
Whole-repository documentation compliance is therefore not claimed.

No failed live outcome was re-scored. The seed2 offline layout environment
failure remains in comparison/g7_seed2_layout.log; successful corrected command
output is comparison/g7_seed2_layout_attempt02.log. It changed no product bytes.
