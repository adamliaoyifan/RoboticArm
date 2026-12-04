# 2026-10-29 -- Leaf batch implementation review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Reviewed uncommitted distance implementation/tests above clean base commit 6f75902202081ee59077faac62289400adfb627d (working tree has these two modified files). Independently ran test_cargo_distance_query.py: 18 passed in 1.53s. No representative or timing campaign run; no product edits.

Search order and logical visit charging remain in the same locations. This is not yet the previously authorized equivalence/performance acceptance:

1. The new frozen-clock test compares chunk=1 versus chunk=8 of the same modified implementation, not the frozen original. It omits lower_bound_m, complete, full cell/identity/grid fields and bit-pattern assertions. Add the already requested old-vs-new offline comparison, including advancing fake-clock deadline boundaries; zero timeout and invalid 201ms alone do not cover intermediate expiration.
2. _LeafChunkCache._rows retains every visited leaf matrix and block-bound matrix within the point chunk. Single allocation is bounded, aggregate retained memory is not one leaf. Report peak sum of matrix nbytes plus cache overhead, actual computed point-volume pairs and unused speculative rows, separately from unchanged logical examined_cells. With C cached cell entries and L cached leaf bounds, matrix payload is up to 8*8*(C+L) bytes, before metadata and arithmetic temporaries. Derive the workload/budget bound and verify chunk release; do not claim single-leaf total memory.
3. Lines 270-272 also batch leaf-bound arithmetic used to sort/prune leaves, not only voxel distances within a selected leaf. Either keep that small extension explicitly in the equivalence matrix (bounds/order/equal ties), or leave bound arithmetic scalar for the narrower change. No observed changed answer is asserted by this review.

Keep the next step finite: complete the already scoped equivalence/resource checks, then fixed-input 3+30 paired performance. Only afterward run affected b0/b20 representative gates. No whole matrix or B rebind authorized by 18 passing tests.

## Pointers

- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/luggage_perception/cargo_distance_query.py`
- `/tmp/elfin-occ-reader-split-g1/src/luggage_perception/test/test_cargo_distance_query.py`
- `docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4b-g2.md`
