# 2026-10-08 -- ST09 lineage retrospective

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Integration head is `fb26620` on `integration/st09-converge-i-g3-fix`
(158 commits after ST08 base `1795a69`). Component heads A, B, C, C0, D,
E3, PD, and the g3/g4 foundation are ancestors. The QP experiment
(`555dbc5`) stays outside production. Last scored deploy n=3 runs stop
at 2/3. The instance-admission fix is frozen and install-matched; the
post-fix n=3 has not started. S6 and S7 stay unsigned.

## Pointers

- `integration/st09-converge-i-g3-fix` at `fb26620`
- `docs/status/evidence/frame_migration/ST09-parallel-I-s5/SUMMARY.md`
- `docs/agents/reviews/2026-10-08_1636_st09-instance-workpackage-close.md`
- `docs/status/evidence/two_box_confirm/`
