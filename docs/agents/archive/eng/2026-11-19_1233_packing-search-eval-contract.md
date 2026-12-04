# 2026-11-19 -- EVAL-CONTRACT implementation

- role: eng
- agent: codex-contact
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: EVAL-CONTRACT
- base_revision: 2e45cc64befcf5933da7c0fec11ac1d262b8d11f
- started_at: 2026-11-19T12:35:46+08:00
- completed_at: 2026-11-19T12:45:42+08:00

## Summary

Added a finite per-seed product report and read-only Claude/glm-5.3 evaluator
contract draft. Existing campaign completion/capture classification is reused;
product success requires original3 and each mixed seed's first three independently.

## Requirement

- Plan7ae8f6a51619b4027149c0b85188592ef1fdf284, EVAL-CONTRACT generation1.
- Preserve original30 prefixes, mixed cap10, exact historical argv provenance,
  complete stage/capture stop semantics and first-three product failures.
- Qualify real CLI healthy and named negative controls; no simulator/evaluator
  launch or runtime edits. Root owns final build, freeze and dispatch.

## Changed

- `scripts/production/packing_search_report.py`
- `scripts/production/test_packing_search_report.py`
- `docs/plans/PACKING_SEARCH_EVALUATION_DRAFT_20261119.md`
- `docs/status/evidence/packing_search_optimization/20261119/O6/`

## Verification

- `/usr/bin/python3 -m pytest -q scripts/production/test_packing_search_report.py scripts/production/test_qualification_campaign.py`:17 passed,0 failed/error/skip.
- `/usr/bin/python3 scripts/validation/gate_controls.py --config docs/status/evidence/packing_search_optimization/20261119/O6/controls-input/controls.json --output docs/status/evidence/packing_search_optimization/20261119/O6/controls-result-final`:9/9 passed, exit0.
- Healthy full10 and bounded-after3 pass; missing case, prefix, capture,
  owner-complete/product-failed, completion prefix, owner contradiction and
  identity controls fail with exact named rules. Existing output remains intact.

## Result

- pass at `e24cf3d4` for scoped evaluator draft and offline product judge.
- Live new original3 and seeds0/1/2, root build/freeze/rehearsal, native replay
  finalization and actual timeout branches are not_evaluated in this unit.
- GEN6 literal parent argv was unavailable; canonical command and actual
  profile/build receipts are identified separately. No historical success reused.

## Pointers

- `docs/agents/discuss/2026-11-19_1233_packing-search-eval-contract.md`
- `docs/plans/PACKING_SEARCH_EVALUATION_DRAFT_20261119.md`
- `docs/status/evidence/packing_search_optimization/20261119/O6/README.md`
- `docs/status/evidence/packing_search_optimization/20261119/O6/manifest.json`
- `docs/status/evidence/packing_search_optimization/20261119/O6/controls_summary.json`
