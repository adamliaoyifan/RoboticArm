# 2026-10-20 -- Discrete luggage workload

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: ULD-INCH-20261020
- subtask: DATA
- base_revision: b6ded5e9cbdb624fd7388f1725be5037d4f1ba49
- started_at: 2026-10-20T09:47:35+08:00
- completed_at: 2026-10-20T09:57:32+08:00

## Summary

RL batch workload now samples only repository inch22/24/26 complete dimension triples.

## Requirement

Pinned plan `599c96a8`: discrete online/manifest sampling, configurable weights,
provenance, 700 disjoint cases, tests and actual ULD train/evaluation smoke.

## Changed

- `research/step-bpp-topk/topk/packing_rl/`: catalog, workload, config, episode source, checkpoint identity, documentation.
- `research/step-bpp-topk/cfg/packing_rl/batch.yaml` and batch campaign generation CLI.
- Focused discrete workload and semantic identity regression tests.

## Verification

Commands from workspace root unless stated; Python below is
`research/step-bpp-topk/_artifacts/venvs/topk-core/bin/python`.

- In research repo: `_artifacts/venvs/topk-core/bin/python -m pytest tests/packing_rl tests/topk -q --junitxml=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_inch_20261020/pytest_final.xml`: 107 passed.
- Python `research/step-bpp-topk/scripts/topk/train_uld_rl.py train --config docs/status/evidence/uld_inch_20261020/smoke_config.json --out docs/status/evidence/uld_inch_20261020/train_smoke02`: passed, 1 update / 4 transitions.
- Python `research/step-bpp-topk/scripts/topk/batch_campaign.py evaluate --checkpoint docs/status/evidence/uld_inch_20261020/train_smoke02/last.pt --split test --cases 1 --out docs/status/evidence/uld_inch_20261020/eval_smoke02`: passed.
- Imported `docs/status/evidence/uld_batch_policy/audit_campaign.py`, called `audit_trace(Path('docs/status/evidence/uld_inch_20261020/eval_smoke02'))`: all 60 transitions / 29 placements valid.
- `git diff --check` in research repository: passed.

## Result

Pass at research `c74b17e`, following `4e3b520`. Initial identity mismatch diagnosed
and corrected with preserved evidence; full training not run. No changes to live
Gazebo catalog, existing source dimensions, reward or orientations.

## Pointers

- `docs/plans/2026-10-20_uld-inch-workload.md`
- `docs/agents/discuss/2026-10-20_1000_uld-inch-workload.md`
- `docs/status/evidence/uld_inch_20261020/SUMMARY.md`
