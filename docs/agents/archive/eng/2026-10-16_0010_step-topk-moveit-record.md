# 2026-10-16 -- STEP-TOPK MoveIt probe record

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Recorded the three MoveIt teacher-search rounds and the validator comparison.
No code was changed. The numbers were read back from the evidence manifests
and reports.

Rounds 1 and 2 produced 0 routes accepted by both MoveIt and MuJoCo. Round 3,
with 8 mm planning padding and 20 mm placement clearance, produced 24. Six
further MoveIt-complete plans fail MuJoCo only as self-collision and are not
labels. The aborted padding diagnostic is not a scored round.

## Pointers

- Record: `docs/status/evidence/step_topk/2026-10-16_moveit_probe_record.md`
- Rounds: `docs/status/evidence/step_topk/moveit_probe/`
- Validator comparison: `docs/status/evidence/step_topk/validator_v3/2026-10-15_2310_8b789a1/README.md`
