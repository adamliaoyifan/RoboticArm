# 2026-10-16 -- B1 idempotency follow-up

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed 540183f9 and evidence follow-up 7171292e. Deep snapshot record
freezing and explicit same-snapshot projections address those prior findings.
B1 idempotency acceptance remains open on two concrete cases below.
No product edits or simulation. Unrelated dirty motion_planner_node.py left
untouched. Focused store tests: 58 passed, no skips; broader reported suites
were not independently rerun.

## Findings

1. P2 -- _remember includes permanently pinned RESET entries in the same
   processed_cap budget as ordinary operations. With cap=1, reset1 remains
   cached while a newly accepted NOTE_EVENT is immediately evicted. Replaying
   the identical event returned accepted and advanced change_token 1 -> 2.
   Four unique RESET operations retained four entries despite cap=1. The
   default cap delays this condition but does not change the algorithm.
   Give ordinary operations an independent bounded retention budget and
   define a bounded epoch-aware reset replay contract; do not rely on resets
   being rare as the memory-bound proof. Test pinned saturation followed by
   exact event replay and stale destructive retries.
2. P2 -- _apply_locked still lets stamp dedup override a known operation-id
   content conflict. Actual accepted INTEGRATE_VIEW i1, stamp=(11,0), point
   (0,0,0.5), followed by dataclasses.replace of that exact request with point
   (0.4,0.4,0.5), returned STAMP_ALREADY_INTEGRATED rather than
   OPERATION_ID_CONFLICT. The new conflict test also changes the stamp, so it
   misses this branch. No second write occurred; this is classification and
   contract enforcement, not a demonstrated occupancy mutation. Check known
   ID exact replay/conflict first; use stamp dedup only for an unknown ID.

## Acceptance Closure

Keep already closed deep-freeze and projection findings closed. Add the two
specific counterexamples above rather than broadening this into another
simulation campaign. B2/B3 consumer and execution wiring remains deferred.

## Pointers

- `540183f99f95734d906101aaaf32382276ce37f3`
- `7171292e`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/occupancy_map_store.py`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/test/test_occupancy_map_store.py`
- `docs/agents/reviews/2026-10-16_1113_occ-b1-review.md`
