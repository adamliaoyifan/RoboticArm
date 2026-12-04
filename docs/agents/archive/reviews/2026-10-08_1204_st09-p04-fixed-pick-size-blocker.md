# 2026-10-08 -- P04 repair and recurring pick-size blocker

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Report-based review only; raw artifacts and source not independently inspected. Commit 370fdec retains p04 while the scoped mask arrangement reproduces the short-transit improvement (0.073 to 0.014 rad). Accept this as verified correction of the tested static-follow interface interference, not validation of Run08's long motion or general tracking safety. No simulation or code change performed here.

Mask equivalence depends on invariants: only p04 uses 0x01, only the current attached box uses 0xFE, and every object expected to collide uses an intersecting mask such as 0xFF. Assert this registry and restore normal masks on detach/reset/failure; a stale filtered box or a future 0x01 shape can broaden the exclusion. Reported release/container contacts confirm that interaction, not every possible pair.

The current n=3 blocker is pre_grasp rejection with an approximately 1.25 m perceived standard box, recurring after Run05's similar size anomaly. This is upstream of carrying and should not trigger more joint2 tuning. A repeated symptom does not prove the same root cause. Do not infer contacts or exact invalid-start mechanism from the MoveIt code alone.

First use existing authorized_pick and selected-window dimensions to join acquisition stamp, source, epoch/instance, detector geometry and submitted scene box. Locate the earliest boundary at which the oversized dimension appears. If the selected frame is already oversized, inspect its actual cloud/mask, coordinate frame, PCA/extent calculation and retained-state provenance; if only the response or scene changes size, investigate that specific transfer. Keep these as competing hypotheses, not attributions. Catalog dimensions may diagnose a discrepancy but must not replace perception values to force a pass.

Use the failed case offline when its input cloud/metadata and pre_grasp scene were captured. Otherwise classify evidence incomplete and add targeted boundary capture before another diagnostic run. Avoid another full three-box rerun without capture or a demonstrated repair. Preserve p04/start/wait policies; no planning budget increase or collision relaxation. N3 and S6/S7 remain unsigned.

## Pointers

- `docs/agents/reviews/2026-10-08_1116_st09-p04-interface-fix-decision.md`
- `docs/agents/eng/2026-10-08_0030_contract-freeze-n2.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- Reported run IDs: `p04_filter02`, `2026-10-08_n3_p04_filter01`.
- Reported candidate: `370fdec`.
