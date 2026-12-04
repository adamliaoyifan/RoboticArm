# 2026-09-18 -- Place stacking, scoring, and occupancy contract

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The live Humble place path can stack on a previously committed box top, but
it does so by sliding a footprint over `surface_map_2d` and ranking with a
flatten-first score, not by sampling a pose prior. Occupancy for the next
place is an explicit cargo-map commit, not physics. That contract is now in
architecture and locked by unit tests.

## Changed

- `docs/architecture/placement.md`
- `docs/architecture/README.md`
- `docs/architecture/container_geometry.md`
- `.cursor/rules/placement.mdc`
- `docs/agents/INDEX.md`
- `src/luggage_packing/test/test_placement_solver.py`
- `src/luggage_perception/test/test_cargo_map_commit_contract.py`

## Verification

- `python3 -m pytest src/luggage_packing/test/test_placement_solver.py src/luggage_packing/test/test_placement_scoring.py src/luggage_packing/test/test_placement_reason_codes.py src/luggage_perception/test/test_cargo_map_commit_contract.py`: 39 passed.

## Pointers

- `docs/architecture/placement.md`
- `docs/architecture/README.md`
- `src/luggage_packing/test/test_placement_solver.py`
- `src/luggage_perception/test/test_cargo_map_commit_contract.py`
