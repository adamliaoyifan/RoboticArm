# 2026-10-17 -- Original target half-turn diagnostic

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

8488cea2 adds bounded exact-scene rigid-tool heading comparison. Clean original_target_heading01 runs eight native checks: four captured requests and four local TCP Z half-turn variants, all refused. Audit verifies unchanged box poses/dimensions, scene, TCP origin, budget and contact normal in each pair, with pi relative tool rotation. Every half-turn response includes prior-payload/OCC voxel contacts, so tool orientation alone cannot admit this fixed box target. Contact lists are bounded: absence of camera contacts cannot prove their elimination. No IK, alternate-pick authorization, complete trajectory or execution claim. Model hash matched, all exact CDRs preserved, domain8 empty after owned teardown. Next inspect fixed payload envelope against unknown near-wall volume and measurement resolution before implementing heading alternatives; no unknown-space relaxation. F1/F2/F3 and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_target_heading01/audit.json`
- `docs/status/evidence/placement_prior/g1/original_target_heading01/result.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/tool_heading_replay.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
