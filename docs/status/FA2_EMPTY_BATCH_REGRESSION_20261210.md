# FA2 empty-batch premature producer termination

Frozen891158ce matrix remains untouched in /tmp/elfin-planning-step1-4. First completed B seed1 returns PLAN_READY in41.805s with score prefix(false,12), only2/32 slots and4/64 native used; earlier frozen baseline selected prefix(false,10), so fast return is not an accepted optimization. Matched seed1 baseline is still running at this diagnosis.

Raw trace proves batch8 and9 each consumed64 raw rows with0 selected/0 pending anddone=false. LayerBudgetSchedule.select_positions inferred ACTUAL_LAYER_ALLOWANCE_EXHAUSTED from `not ready` even though no positions existed. Both floor and floor_continuation requested handoff; generator then ended. Batch10 raw0/done=true caused NO_REMAINING_LAYER_ALLOWANCE. There were30 remaining slots. Strict prefix pruning exposed this preexisting empty-generation-batch bug; it does not prove layout dominance itself incorrect.

Controlled reproduction: real LayerBudgetSchedule + PositionBatchSource,128 progress/refusal rows followed by a valid candidate, fixed clock and unused quotas. Old code raises phase_yield_requested after the first empty batch. Initial test spelling compared empty list to tuple and was corrected before causal reproduction; both logs preserved. Fix requires at least one retained position before inferring a blocked layer. Empty visits retain the producer; actual blocked floor credits still hand off, exhausted source still releases upper reserve.

44 source behavioral controls pass in separate /tmp/elfin-fa2-empty-batch. No modification to active matrix artifact/install, no main install/master change. Must integrate only after frozen matrix finishes, preserve original results, then rebuild and evaluate a new generation. No native quality/performance acceptance for this fix yet.

Evidence: /tmp/elfin-planning-step1-4/docs/status/evidence/planning_step1_4/20261209/fa_acceptance/fa2_s1_b/ and logs/empty-batch-before-valid.log, logs/empty-batch-after.log.

## Frozen matrix result

All nine units captured complete and owned nodes stopped. All three reference pairs regress: A score starts (false,10,false), B (false,12,true); each A has14 unique valid certification results, each B4. Deduplicated has3/4/4 valid results with the same worse layout. Apparent wall ratios14.57–14.84x are rejected as premature termination, not performance gain. Original outputs remain untouched in fa2_matrix_result.json. Fix integrated as9fa60b57; installed regression and generation2 gate remain pending.
