# 2026-10-16 -- Validated offset grasp input acquired

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint 118d2189, isolated runtime clean. Dynamic detector previously called center_suction_evaluation and bypassed the footprint evaluator; confirmed by live capture (one centre proxy) and source. Restored SuctionPatchEvaluator on exact joined depth/instance/top inputs without changing thresholds. Live acquisition03 now emits three evaluated noncentral candidates, box-local XY approximately (26.88,-11.81), (68.30,16.20), (-52.04,12.10) mm, with exact request CDR. These are new simulation sensor inputs, not historical original-case proof. Prior still refuses static_empty OCC; no pickup/place performed. Driver shutdown aborted after durable evidence (exit 250); unresolved and not a passing end-to-end run. All sim/bridges stopped.

Added exact typed service request/response capture before response index remapping and non-scored acquisition-only stop at detection hook. 58 tests pass, 1 skipped; detector callback test proves empty patch output is preserved without centre fallback. Existing source-string sim-launch test replaced with default configuration behavior, default stays legacy. Acquisition01 used pre_pick fault too early and acquired nothing; acquisition02 centre proxy excluded as validated grasp evidence. No samples scored and no performance claims. Next: owner-driven initial measured OCC observation, replay exact portal/cert failures (previous baseline 52 route failures with GOAL_STATE_INVALID -27), resolve shutdown abort, then full binding/cycle and paired performance. CORE remains incomplete.

## Pointers

- docs/status/evidence/placement_prior/g1/dynamic_acquisition03/measured_input_summary.json
- docs/status/evidence/placement_prior/g1/dynamic_acquisition03/checkpoint.json
- docs/status/evidence/placement_prior/g1/dynamic_acquisition02/diagnosis.json
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
