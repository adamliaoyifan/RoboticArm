# 2026-11-16 -- Deep placement failure diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Executed three-box frozen-input local diagnosis: 60 deep requests plus three successful controls. 48 entry collision refusals, two entry IK failures without candidate callbacks, two departure IK failures without recorded collision, eight local-valid requests. Added stage counters and seed outcomes only; no Policy behavior change. Invalid synthetic request generation preserved and excluded. Whole-chain connections/certification remain incomplete; no executability claim.

## Pointers

- `docs/status/evidence/deep_placement/20261116/REPORT.md`
- `docs/status/evidence/deep_placement/20261116/distribution.json`
- `docs/status/evidence/deep_placement/20261116/manifest.json`
- `src/luggage_planning/src/grasp_local_check_node.cpp`
