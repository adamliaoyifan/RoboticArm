# 2026-09-30 -- ST07 transform admission repair

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`4be40d8` still selected a path before rejecting a bad container transform, and `BuildMotionSequenceV2` treated an illegal phase and a NaN height as a successful place. `f4644ac` admits the transform and the build request first, and compares one fixed v1 `SelectPlacePath` callback against `074daf3`. This is not acceptance and does not clear ST08.

## Pointers

- `f4644ace6a1de2216e13438c8c3d43cee2f69d13`
- `docs/agents/discuss/2026-09-30_1159_frame-stage-07-g2.md`
- `docs/agents/reviews/2026-09-30_1549_st07-reacceptance.md`
- `docs/status/evidence/frame_migration/ST07-repair-20260930/summary.md`
