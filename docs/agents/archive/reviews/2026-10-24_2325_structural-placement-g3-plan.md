# 2026-10-24 -- Structural placement and chamfer G3 plan

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User-approved direction recorded in plan commit 33ba6745 on isolated documentation branch agent/reviews/placement-structural-g3-plan, product base fd8f57a1. No implementation dispatch, product edit, simulation or shared install change.

Online strategy is structural proposals with shared exact hard gates, inexpensive adjacency/depth ranking and lazy grid fallback; EMS and expensive future-layout F/P remain offline. Plan freezes DTO/session ownership, candidate provenance and caps, stable grid mapping, shared budgets and failure taxonomy, tests, benchmarks and staged ownership. Public DTOs remain deeply immutable; the bounded session is the only mutable coordinator, updated through explicit methods.

Chamfer plan uses existing descriptor/hash and height-dependent centre-domain helpers, validates the complete conservative box and actual support independently, rejects missing descriptors, and separates final containment from through-aperture transit semantics. Existing solver uses contains_oriented_box_through_aperture; full final containment must not be inferred from that predicate. Independent SAT checks are required before treating legacy crossed-corner compatibility as a valid oracle.

## Verification

- Read current integration HEAD fd8f57a1, container geometry helper definitions and solver hull predicate.
- Plan-only commit; git diff --cached --check passed. No tests run for documentation-only change.
- Implementation and product witness remain dispatch_ready=no; future tasks must pin this plan commit and actual accepted dependency revisions.

## Pointers

- /tmp/elfin-placement-structural-g3-plan/docs/plans/PLACEMENT_STRUCTURAL_SEARCH_G3_20261024.md
- 33ba6745
- /tmp/elfin-master-pack-baseline-g3/src/luggage_description/luggage_description/container_geometry.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_packing/luggage_packing/placement_solver.py
