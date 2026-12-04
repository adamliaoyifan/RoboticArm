# 2026-10-07 -- Freshness versus scene validity

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Conceptual review based on the user's timing and contract report; no code or simulation. The reported 120 s budget and 121.9 s attributed work supersede the earlier assumed 180 s and unexplained 58 s remainder for this run.

Admission-time freshness and immutable search snapshots correctly separate request-wide preconditions from candidate failures. Rechecking the same acquisition timestamp after each certified candidate cannot be repaired by selecting another slot.

An outstanding lifecycle question remains: if planning lasts longer than the 10 s freshness window, what produces the genuine execution-time observation? A fresh image is insufficient unless it observes the relevant cargo region with adequate coverage. A carried box or arm may occlude that region. Before another run, specify observation availability and the action when it is unavailable; never refresh timestamps administratively.

Distinguish observation age, map content identity and route validity. Old observation age signals uncertainty, not proof of physical movement; unchanged revision or geometry_hash does not establish unchanged occupancy. Use a separate content identity including heights and collision-relevant geometry. A new measured snapshot may permit revalidation of an existing route without repeating placement search; if relevant occupancy changes, revalidate or replan against it. Any relaxation based on controlled static scenes would be a separately approved policy, not an implicit consequence of freezing the planner snapshot.

No proposal to widen the 10 s gate. Near-term verification should record genuine acquisition at admission and execution, coverage, both content identities and route revalidation outcome. This establishes whether the declared lifecycle can actually execute a route whose planning duration exceeds the freshness window.

## Pointers

- `docs/agents/reviews/2026-10-07_0951_st09-map-freshness-boundary.md`
- `docs/architecture/placement.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
