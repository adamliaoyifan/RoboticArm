# 2026-10-13 -- G2 portal payload chain: Cursor (blocked)

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- base_revision: e3a1968cd6f15a99c8f98ea16f0a02e78db0e585
- started_at: 2026-10-13T21:12:02+08:00

## Summary

G2 passes offline on the frozen 828-slot request: two cold-reset runs at 9ed7f96 (dirty 0, source==install) each returned a
fully certified route (slot 794 in 39.4 s search, slot 793 in 56.7 s; certify 0.79 s / 0.70 s). The earlier "blocked" note was
superseded by the 2026-10-14 review. Fixed after review: scene-bound checker lifetime and complete scene digest; entry-chain
same-pose retreat twins; classifier XML/limits; scene-aware capture dedup; full certification capture. Slot-794 refusal replayed
exactly: PORTAL_TRANSIT sample 514/2702, 0.6 mm, planner knots all valid, so it is interpolation between knots, not scene/TF. Joint
edges now get dense knots and an interpolation check with the certifier's own sampling. Margin of run02 is 3.3 s; n=2, no
per-attempt rate claimed. Evidence: `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`.

## Pointers

- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/` (summary.json, verdict.md, final_run01/02, diagnostic/cert_replay_794)
- `docs/agents/reviews/2026-10-14_0952_baseline-g2-progress-review.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`

## Open

- Branch `agent/eng/master-pack-baseline-g2` @ 9ed7f96 is not merged into master; integration is a reviews decision.
- No Gazebo, n=3 or SEED-CHAIN was run; G2 is not an online placement claim.

- Follow-up 2026-10-14: added the offline all-portals-rejected test (production admission chain, 0 edge submissions, UNREACHABLE, not BIN_FULL); the slot-794 replay source now points to `superseded_final_run02_0c8a470`. Test-only commit after 9ed7f96.
