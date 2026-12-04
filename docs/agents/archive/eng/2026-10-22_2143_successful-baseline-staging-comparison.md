# 2026-10-22 -- Successful baseline scene and staging comparison

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Compared last scored2/2 success7377959a/gate3_aprime_r5 with G4 live02.
Saved scene_tf files byte-identical, also matching10-22 live151711. Source/log
comparison finds r5 already rejected colliding carrying staging nodes, then
allowed direct home-to-portal when no staging survived. Actual box0 submitted
8-leg route has no inserted staging segment. Later a71df14a adds a hard
staging endpoint gate; G4 has70 no_valid_staging rows, excluding the previous
direct-entry opportunity. Enlarged payload and other preparation differences
also exist. No claim that removing the gate guarantees conservative-route
success. Old scored2/2 and later337-knot diagnostic are explicitly distinct.
Evidence7afb475c, copied to primary; no product changes or live run.

## Pointers

- `docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/successful_baseline_comparison.md`
- `docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/successful_baseline_comparison.json`
- `docs/agents/discuss/2026-10-22_2028_attachment-geometry-g4.md`
