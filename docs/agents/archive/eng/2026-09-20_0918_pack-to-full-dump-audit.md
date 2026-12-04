# 2026-09-20 -- Pack-to-full dump audit

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Re-read all four kept `pack_to_full` evidence trees. The dumps do not show a
full or unstable bin. They show two sequential pick-path defects (YOLO identity
gate, then `PLAN_attach` cartesian 0.500 from a phantom collision-box top),
with placement remaining healthy and one later box committing.

## Pointers

- `docs/status/evidence/pack_to_full/README.md`
- `docs/status/evidence/pack_to_full/2026-09-18_carryon_n50_attempt1_yolo_gate/`
- `docs/status/evidence/pack_to_full/2026-09-18_carryon_n50/`
- `docs/status/evidence/pack_to_full/2026-09-18_carryon_instrumented/`
- `docs/status/evidence/pack_to_full/2026-09-18_carryon_instrumented2/`

## Result

- outcome: pass
- Four runs, ten per-box dumps plus one pending third YOLO case.
- Packing-to-full and fall-out remain unevaluated.
