# 2026-10-19 -- Measured grasp local joint paths

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implemented user-authorized pickup/place local joint witnesses at a2573aeb, hardened missing-context admission at f3209f3f. Private native checker uses production KDL, 8 bounded seed configurations, up to 2 branches per end, full-arm collision/bounds checks, 5 mm TCP steps, 0.01 rad joint interpolation and 0.15 rad jump rejection. Pickup paths use production measured candidate waypoints; placement probe is a 10 cm container-Z insertion and unloaded retreat. No motion, live scene or OCC mutation. Paths are untimed evidence; full transit and actual-attachment route certification remain mandatory. Measured preparation checks all G for a slot subject to existing budget and returns only witnessed candidates; hypothetical templates remain rigid-only hints. Cache identity now includes pickup pose and immutable pick references. Missing measured pickup context is refused.

Exact prior-10 selected detection replay: C060_030 (box-relative XY +47.997/-9.854 mm) and C070_032 (+97.998/+0.141 mm) each obtain two pickup and two place branches. C040_030 and C050_030 do not obtain valid place branches in this bounded direct search; collision/jump diagnostics preserved, not a global infeasibility proof. Full prior uses cheap rigid screening before local checks (three local queries), returns only the two witnessed candidates, and binds C060_030 to the existing production pick consumer. Final clean f3209f3f integration cold READY 4.898149 s, cached READY 0.731093 s; evidence matches cache exactly. Stale map and unconfirmed OCC refused; native blocked-scene and wrong-model negatives refused. Both domains empty after owned teardown. 90 focused tests and build pass. Initial compile overload error and one fixture failure preserved with subsequent fixes. No F1/F2/F3, execution, full-transit or speedup claim.

## Pointers

- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `docs/status/evidence/placement_prior/g1/local_grasp_validation01/result.json`
- `docs/status/evidence/placement_prior/g1/local_grasp_validation01/audit.json`
- `docs/status/evidence/placement_prior/g1/local_grasp02/result.json`
- `docs/status/evidence/placement_prior/g1/local_prior_integration02/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
