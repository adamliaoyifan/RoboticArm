# 2026-10-16 -- Transit interior collision reproduced offline

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress through new native evidence. Unscored fresh_views_cycle03 at d29aa608 stopped at final certification: PORTAL_TRANSIT collided; seven other legs passed. Preserved raw MoveGroup scene/goal/result, certificate request and bag. Native offline check of 34 raw and 34 retimed knots found no collisions, but sample 6228 and two following samples collided with the container in BOTH certificate and pre-submission scenes. First failing state lies on original segment 27 at fraction 0.6557377049; distance to its line 3.14e-16 rad; retimed knots unchanged. This excludes retiming displacement and scene mismatch for the reproduced states. Final safety gate worked. No claim about exact internal OMPL resolution, which was not captured. No code changed this turn. Own stack stopped, domain residuals empty. Next investigate bounded interior-path validation/recovery; post-release observation and latest execution-wait repair still need live coverage. Goal and F0-F3/performance incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/fresh_views_cycle03/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle03/offline/replay.py`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle03/offline/result.json`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle03/offline/submission_scene.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
