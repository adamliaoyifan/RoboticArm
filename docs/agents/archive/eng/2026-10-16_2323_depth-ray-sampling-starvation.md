# 2026-10-16 -- Measured depth ray sampling starvation repaired

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed by exact volume diagnosis. This turn generated targeted observation IK proposals, screened endpoints with the native full-robot checker and preserved scene, then ran one unscored two-box acquisition at b41e44b4. Replacing the third observation with a high central view did not clear the three target cells. First-box prior returned NO_VALID_GRASP and fallback exhausted budget; second box never ran. Do not adopt that experimental view as an improved fixture. Owned simulation was stopped and domain 7 verified empty.

Exact captured optical clouds and acquisition-stamp TF revealed why. The new high view's floor rays stop before the target cells under the unchanged terminal-band policy. Original portal observations have two valid sampled-walk rays per target cell, but fixed stride phase drops every one; the same ordered clouds repeat the blind spot. Full-ray vs selected-ray counts are preserved in ray_coverage.json.

Commit 360024d1 rotates the bounded stride phase across fresh admitted depth acquisitions; maximum 2000 ray walks/frame, terminal bands, all hit processing, occupancy thresholds and owner admission remain unchanged. Prior remains read-only. A behavioral regression checks that both separated rays eventually establish free space without clearing terminal or unrelated cells. The old revision reproduces [free, unknown]; new test requires [free, free]. 24 focused depth/observer/volume tests pass; perception build passes (existing missing in-package YOLO weight warning; runtime launch uses explicit shared weight path).

Exact 12-frame offline mapper comparison: fixed phase leaves all three target cells unknown throughout; rotating phase gives [free,unknown,free] after frame 2 and all free after frame 3. This diagnostic is not an owner-admitted live map. No live test at repair commit yet. Next restore original lower_after_side observation fixture and repeat two-box run with the sampling fix. F0-F3 and performance remain incomplete; no planning speedup or full reliability claim.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/ik/result.json`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/collision.log`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/ray_coverage.py`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/ray_coverage.json`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/sampling_replay.py`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/sampling_replay.json`
- `docs/status/evidence/placement_prior/g1/occupied_observation01/validation.json`
- `docs/status/evidence/placement_prior/g1/targeted_depth_cycle01/result.json`
- Isolated product commit `360024d1`.
