# 2026-10-16 -- Correct incomplete carrying OCC repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn progressed capture and identified missing carrying OCC, but its first fix was incomplete. Source audit during carry_occ_cycle01 found scene_boxes_from_snapshot uses legacy local XY and fixed .30 m slabs. Exact successful planning scene CDR confirms those wrong-frame obstacles while certification has transformed measured columns. Run at 0bcf8cd5 still fails CERT_COLLISION; no place executed. Owned sim stopped/domain empty after 95.8 s.

Repaired by injecting producer edge_scene_states into graph planning for carrying/unloaded, sharing the measured world-column construction already used by endpoint checks and certification. Added behavioural test inspecting actual edge scene input with rotated container, nonzero translation, floor and .42 m measured height. 77 tests/build pass. Next full measured rehearsal on new installed revision; do not claim complete placement or speedup. Goal remains active.

## Pointers

- `docs/status/evidence/placement_prior/g1/carry_occ_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/carry_occ_cycle01/scene_parity.json`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/route_producer.py`
