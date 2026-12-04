# 2026-10-13 -- G1 portal goal capture: Cursor

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: MASTER-PACK-20261013
- subtask: BASELINE
- base_revision: e5d792b86384f5ab16f2a4348968f964f4a567ff
- started_at: 2026-10-13T19:45:00+08:00
- completed_at: 2026-10-13T20:25:00+08:00

## Summary

User-directed, non-scored diagnostic after the G1 evidence close-out. G1 stays blocked.
Instrumentation committed as `e3a1968cd6f15a99c8f98ea16f0a02e78db0e585` (branch
`agent/eng/master-pack-baseline-g1`). One capture rehearsal: all 4 failing PORTAL_TRANSIT
goals are in collision between the attached `b-payload` and `elfin_link1`.

## Requirement

Capture exact pre-call portal goal, scene, attachment and ACM; separate collision, limit
and goal-constraint causes; verify the existing hook and a full SelectPlacePathV2 capture
separately. No capacity rescan, lattice switch or seed-chain.

## Verification

- Offline: `src/luggage_planning/test/test_portal_capture_boundary.py` (hook splits goals equal at 3 dp, records the pre-call ACM before validity mutates it, scene bytes round-trip; Select request round-trips exactly; classifier separates constraint/limit/collision/residual) plus the old `tests/st09_parallel/I/test_portal_submission_capture.py`: 6 passed.
- Live, hook: 4 records, exact goals, scene bytes, ACM matrix, certifier validity; index 4 exact goals (88/88/36/36 occurrences).
- Live, Select capture: 222500 B request, sha256 matches the index, deserializes (828 slots, request_id place-v2-2).
- Classification: 4/4 GOAL_IN_COLLISION; constraints match goals, goals inside URDF limits, contact elfin_link1 vs b-payload; payload attached at suction_contact_frame with touch_links link5, link6, suction_contact_frame, suction_panel and no ACM entry.
- Run identity: head e3a1968, dirty 0, domain 7, graph planner, 60 s budget unchanged, 1 box; ended PLANNING_BUDGET_EXHAUSTED; stack stopped, 0 residual processes. Attempt 1 aborted pre-case (leaked PYTHONPATH, WRONG_OVERLAY) and is kept.
- Not established: MoveIt's own contact list; MoveIt effective limits; why portal goals ignore the payload (hypothesis); selector replay of the captured request.

## Result

- outcome: blocked (G1 unchanged; diagnosis only)
- evidence: `docs/status/evidence/master_pack_recovery/2026-10-13_g1/capture/diagnosis.md`

## Pointers

- `docs/agents/discuss/2026-10-13_1639_master-pack-baseline-g1.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g1/capture/`
- `e3a1968cd6f15a99c8f98ea16f0a02e78db0e585`
