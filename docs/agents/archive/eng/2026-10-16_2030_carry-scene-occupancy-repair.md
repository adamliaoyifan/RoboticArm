# 2026-10-16 -- Carrying graph omitted occupied snapshot geometry

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed native failure localization. Added lossless successful carrying MoveGroup boundary capture (b2405065; two roundtrip tests/build pass) and ran exclusive carry_scene_capture01. Whole route still refused certification. Raw 176-knot MoveGroup trajectory passes native checks on exact submission scene, but final five knots collide with snapshot cells on exact cert scene. Container/pedestal messages match and attached rigid transform is equivalent; occupied cells absent from submission. Source confirms GraphRoutePlanner._scenes omitted carrying placed_boxes. Repaired carrying snapshot propagation, with behavioural regression; 78 tests/build pass. This is a demonstrated mismatch repair, not proof all full-route collisions are resolved. No place executed. Owned simulation stopped, domain 7 empty.

Next full measured rehearsal on repaired installation; retain full certification and diagnose any remaining failures. Full functional gates and paired performance remain unverified; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/carry_scene_capture01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/carry_scene_capture01/compare/submission.log`
- `docs/status/evidence/placement_prior/g1/carry_scene_capture01/compare/cert.log`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/reachable_graph.py`
