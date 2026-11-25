# 2026-11-26 -- Capacity release transport and diagnostic capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: 0015e996a05c291782dd9f50eaf8a644baf279de

## Summary

Direct eng/reviews/test continuation authorized by user; no external dispatch or independent-review claim. Recovery generation: coverage1 PASS, original3 2/3 then native release baseline snapshot unavailable nine times; no detach submission. Capacity remains unstarted. Old verdicts immutable.

Separate confirmed capture defect: diagnostic map acquisition uses planning freshness and refuses STALE after failure. Add an evidence-only API that retains epoch/config/page identity and completeness, records age/staleness, releases its lease, and returns only a receipt, never a planning MapSnapshot. Normal planning admission stays unchanged. Controls: fresh/stale evidence, epoch/config/page mismatch, truncated pages, unchanged stale planning refusal, driver preserves primary cause. Native owner control must verify actual stale lease/pages before freeze.

Transport root cause remains open. Run the bounded read-only installed-native transport experiment in the evidence PLAN (1000 fresh clients vs 1000 persistent requests, 600s, isolated partition, no Gazebo/mutations). Preserve process/receiver logs. Reproduction requires endpoint/identity evidence; timeout signature alone is insufficient. If absent, instrumentation precedes further product scoring. No timeout increase or physical retry based solely on current hypothesis.

## Pointers

- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
- `docs/status/evidence/capacity_closure/20261125/recovery_generation/evaluation/original3/`
- `docs/status/evidence/capacity_closure/20261125/recovery_generation/failure_review/transport_control/PLAN.md`

## Verification

- Controlled native transport attempt01: first364 fresh clients passed; client364 (zero-based) exhausted9 reads with9 receiver callback executions and9 Host-unreachable responses. The same server then completed1000 persistent-client reads.88.24s total; not a reliability estimate.
- Forced response-address reuse control: first fixed-address client passed; second at the same address/different UUID failed9 times; fresh-address client and persistent1000 reads passed. This demonstrates a transport endpoint-lifetime defect without Gazebo/sensor load. Historical request IDs were not logged, so exact address reuse in the scored failure remains inferred, not retroactively observed.
- Repair: one serialized native worker per spawner, no auto restart/replay, unchanged mutation/identity/deadline guards, explicit shutdown, per-request endpoint/transport diagnostics. Existing one-shot CLI remains for native controls.
-161 focused Python controls passed. Actual native attachment CLI8 controls plus persistent attach/detach×2 control passed9/9. Actual O owner stale capture passes1/1, while the same stale data is rejected twice by planning capture. Initial test-launch import failure and native test recorder type error retained; neither changed product thresholds.
- Next: committed clean build, installed parity/regressions/native controls, new freeze and fresh rehearsal. Then each scored case once; main must pass before capacity. Same-owner authority is not independent review.
