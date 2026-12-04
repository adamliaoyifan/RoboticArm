# 2026-11-10 -- Upper-layer V1 plan saved in isolated worktree

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Saved the Chinese V1 design-only plan in the existing upper-layer worktree,
branch research/uld-upper-layer-g1, based on 5aabe6c9cca21815ed6e6b6346cb652f23aff316.
The plan covers irregular real-luggage support, stationary lower luggage,
perception interfaces, action selection, full-arm and contact validation, and
unresolved acceptance parameters. dispatch_ready=no; no feature implementation
or simulation was started.

At the user's explicit request, removed 67 inherited plan files, 1549 evidence
files, seven historical plan-named review notes and the old research RESULTS.md
from that worktree only. Updated the research README to point to the V1 plan.
Primary-workspace historical plans, coordination and evidence remain intact.
Changes are saved on disk, not committed; do not merge this documentation cleanup
as product source changes. Future evidence must use the primary workspace.

## Verification

Checked that docs/plans contains only ULD_UPPER_LAYER_V1.md, no evidence
directories remain, the old research result is absent, no src files changed,
and the primary historical G1 manifest still exists. Worktree git diff --check
passed. The debug-evidence rule remains as normative instructions, not evidence.
Repository-wide contract validation is recorded below separately; historical
failures do not establish compliance for the whole repository.

## Pointers

- `/tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md`
- `docs/agents/reviews/2026-11-10_1624_upper-layer-perception-boundary.md`
- `docs/status/evidence/uld_upper_layer_feasibility/g1_20261110_01/manifest.json`

Contract check returned 146 FAIL diagnostics, identical to the prior baseline;
none mention this note. The complete per-file/missing-field diagnostics remain
in `docs/status/evidence/uld_upper_layer_feasibility/g1_development/agent_contract_final.log`;
this turn's identical output is `/tmp/uld_v1_contract.log`. No repository-wide
contract compliance is claimed.
