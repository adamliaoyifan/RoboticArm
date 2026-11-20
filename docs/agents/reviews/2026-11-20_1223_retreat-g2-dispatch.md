# 2026-11-20 -- Claude retreat evidence g2 dispatch

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested new Claude tests. Dispatched PACKING-SEARCH-20261119/RETREAT-DATA generation2 to test/claude/glm-5.3, exact plan commit eb24cef9 (full hash pinned in thread). Previous completed collection scope superseded with its Result/evidence preserved. New scope corrects mesh transformations, origin-versus-body distances, OCC attribution and consumer-consistent repair inference. Six native controls at most, one per case,60s/request;4h/2GiB diagnostic cap. No product edits or live/scored runs. File-based dispatch is runnable, not proof of session execution. Used existing regression-closure evidence discipline.

## Pointers

- docs/plans/RETREAT_EVIDENCE_CORRECTION_G2_20261120.md
- docs/agents/discuss/2026-11-20_1223_retreat-evidence-claude-g2.md
- docs/agents/reviews/2026-11-20_1143_retreat-collection-review.md

## Verification

agent_notify succeeded; scoped whitespace check and scripts/check_agent_contract.sh pass. Global git diff --check remains failing on pre-existing EOF blank lines in docs/agents/discuss/2026-11-18_1201_post-refactor-acceptance-claude-g2.md:78 and docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md:87; neither edited here. No global whitespace-compliance claim.
