# 2026-11-04 -- Gen4 S3 rule precedence adjudication

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Accept the reset contract at c95068934bdcaafbc2b80db7e717c4dfe1c8e013 as controlling the explicitly amended L rules for run03, candidate cbdd5364206dca70c89c251b43c681c708e0c5cf, observer binary 21a86b34b33cfae5d1e6551821adcc7d904a892c7ef9732a4c810277ed9201fe. The S3-rule fail remains a historical comparison and is not an additional veto where its rules conflict with the pre-existing reset contract. Unamended S3 gates remain mandatory. This resolves the requested rule-precedence opening; it is a bounded evidence review, not an independent reproduction of all gates or all 55 fixtures.

## Decision

- At most two extra inputs and two extra queries are allowed, with every actual ID judged. Run03 records 18002 inputs and 14402 queries; the contract verdict retains the four extra outcomes. Missing IDs, failed extras or three extras would still fail.
- Reset-affected non-OK outcomes are allowed only with the contract's event/epoch, payload and downstream validity proof. This does not make ACQUIRE_NO_DATA, PAGE_INVALIDATED or EPOCH_MISMATCH universal success statuses.
- Held old views/buffers are invalid immediately but may remain allocated while legitimately owned. Physical reclamation is judged after the final owner releases, within the existing 2s bound, with explicit object evidence. Current-map/cache objects may remain if their ownership is established; an aggregate allowance does not substitute for that proof.
- Normal-window latency, scheduling, health, age, identity, closure, RSS/growth and resource gates are inherited. The 50ms scheduling maximum is unchanged. Consequently run02's 107.145038ms failure is not waived, and run01/run02 histories stay unchanged.
- Every S3-view reason recorded for run03 falls within the amended count, reset-status or ownership-timing categories. There is no recorded old-view scheduling/resource reason requiring a separate waiver. Accept the reported reset-contract L pass for closeout on that basis; do not describe the old judge as having returned pass.

## Evidence checked

- Read FINAL_REPORT_GEN4.md, FREEZE_INTEG.json, L and R verdicts, V verdict, P/H summary, ACTUAL_COMMANDS.log, DRIVER_RESULT.json, supplemental R provenance and the arm1 experiment report.
- Eight frozen Python tools and three binary hashes match the present files. run_formal.sh differs as disclosed: the later 9cc59da1 commit changes the driver and its fixtures only. That repair is not itself qualified by run03.
- Independently recomputed all raw send latenesses: 14402 queries, maximum 19.358654ms; 18002 inputs, maximum 20.008195ms; neither stream contains a >50ms sample. This supports the specific correction of the former scheduling failure, without claiming a field reliability rate.
- Independently checked the L board record: 302 rows, generations 1 through 302 with no missing generation, 100 INVALID events. This checks continuity, not every downstream invalidation semantic.
- Evidence inventory contains 28 file entries whose hashes match and two directory pointers (/tmp/gen4_r_smoke and /tmp/gen4_v_rehearsal2). Call this a 30-entry inventory, not 30 independently hashed files.
- V verdict has all four groups pass and no extra requests; P/H summary has nine clean windows. L contract verdict reports 55/55 windows, zero problems and 202/202 ledger balance checks. R verdict reports strict b20 input manifest, complete inherited recovery metrics and zero problems. These verdicts were read, not independently replayed here.

## Reporting corrections

1. Arm1 directly measured a 70.7ms send delay overlapping a 79.2ms gen-2 GC interval in a newer, more heavily instrumented campaign. It supplies evidence that GC can cause this failure class. Run02's specific 107.145ms event lacked GC instrumentation; call GC its supported explanation, not an unambiguous retrospective measurement or proof excluding every OS contribution. Keep the measured new event and historical inference separate. GC hardening's run03 outcome is supported by the raw scheduling samples above.
2. The automatic driver stopped at phl with exit 1 and did not execute R. DRIVER_RESULT.json correctly retains this. R was manually completed later with the frozen pressure tool/binary, as disclosed. Describe the result as gate-level integration with a documented manual R continuation, not an automatic driver pass or validation of the post-run driver repair. ACTUAL_COMMANDS.log's supplemental R lines omit full argv, so command-level provenance is less complete than for the original automatic stages.
3. The L verdict's inherited provenance text says 'retrospective' and refers to the run02 freeze. For run03 the L judge hash is already included in the pre-score freeze; explain this stale generic annotation in the report without rewriting scored raw artifacts.

## Scope

No live workload, fixture suite or judge rerun was performed. No merge/deployment or new implementation task is dispatched. This adjudication resolves the S3/reset-rule conflict; broader independent audit claims require their own recorded scope. End-to-end Gazebo/robot motion qualification is not implied.

## Pointers

- docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md
- docs/agents/reviews/2026-11-04_1118_octomap-gen4-plan-review.md
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/gen4_closeout/FINAL_REPORT_GEN4.md
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/integ_run03/FREEZE_INTEG.json
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/integ_run03/SUPPLEMENTAL_R_PROVENANCE.md
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/gen4_arm1/EXPERIMENT.md
