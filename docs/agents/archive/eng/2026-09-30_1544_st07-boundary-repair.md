# 2026-09-30 -- ST07 service boundary repair

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

`904a6de` failed acceptance because SelectPlacePathV2 overwrote surface identity and dropped validity, stamp, and grasp version. `4be40d8` decodes both v2 place services through the existing bindings, so those requests fail closed before selection. The historical ST07 Result stays as recorded; this is not acceptance and does not clear ST08.

## Pointers

- `4be40d8f37b93bdad0eb6795f25f67bd536dc825`
- `docs/agents/discuss/2026-09-30_1159_frame-stage-07-g2.md`
- `docs/status/evidence/frame_migration/ST07-repair-20260930/summary.md`
- `docs/agents/reviews/2026-09-30_1437_st07-acceptance.md`
