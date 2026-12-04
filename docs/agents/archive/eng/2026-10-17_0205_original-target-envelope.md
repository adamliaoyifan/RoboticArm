# 2026-10-17 -- Fixed payload envelope and near-wall clearance constraint

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only exact-request analysis establishes measured payload container x maximum0.688108m versus back hull0.745m: clearance56.892mm. Captured private voxel width0.15m versus owner resolution0.05m confirms50mm expansion per side. Payload overlaps recorded expanded unknown columns by33.108–83.108mm in x. Preserving this target and margin requires the remaining unknown boundary band to be no more than6.892mm, before considering other geometry. Existing measured ray evidence does not provide it. Offset or tool heading cannot move the fixed payload envelope.

Generated24 bounded near-back-wall oblique camera IK attempts (three eyes, two targets, two rolls, two seeds), zero solutions. This is not a global unreachability proof; no collision/motion checks or sim runs were spent on failed IK. No product code changed. Next evaluate owner-side localized measured clearance/resolution support; uniform finer grid is constrained by the existing million-cell and20k obstacle budgets and cannot simply be enabled blindly. Do not relax50mm margin, substitute planned geometry, or relabel unknown as free. Original-target acceptance and full goal remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_target_envelope01/result.json`
- `docs/status/evidence/placement_prior/g1/near_wall_views01/ik/result.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_snapshot.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_volume.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
