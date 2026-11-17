# 2026-10-16 -- Campaign 01 final evidence review

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read campaign verdict, baseline/optimized summary, isolated/full-stack trial
reports, baseline runner and witness_02 handoff.json. No runtime edits or runs.
The claimed complete G1/G2 acceptance and causal conclusions require correction.

Direct recomputation from adapter_stage_timings.move_group:
- Isolated: 220 calls, 284.9921 s, mean 1.2954 s/call; 536.365 s total trial
  wall time, fraction 53.13%.
- Full-stack stationary: 238 calls, 305.4549 s, mean 1.2834 s/call; 569.392 s
  total trial wall time, fraction 53.65%.
These do not reproduce 0.35 s/call or 77-88% of total route time. edge_calls.total
contains mixed request dump rows, including null error codes, and cannot be
used as the MoveGroup call denominator. Timing reconciliation is explicitly
unverified in verdict.md, so G1 is partial. No conclusion that call count alone
is the bottleneck is accepted until the denominator and exclusive accounting
are corrected.

In BOTH conditions, req-2a succeeded 3/3 and req-2b failed 3/3. The aggregate
3/6 is observed coverage across two requests, not evidence of 50% stochastic
reliability on one request. More-occupied has one request only, failing 3/3.
G2 is partial; missing workload remains not_evaluated. G3 isolated comparison
does not meet the planned full-stack occupied workload acceptance. Rejecting
the optimization is appropriate, but a noisy first-box P50 change does not
prove route redraws are beneficial or that failed-edge memoization removes
all relevant waste. Those require invocation-level causal evidence.

witness_02 handoff data contradict 'joints did not arrive': continuity error
is zero, final joint error 0.000572 rad < 0.01, and last_verdict is waiting
for hold_not_reached (0.04 s vs required 0.3 s). Action success sim stamp
206.551, final sample stamp 206.68, versus a monotonic deadline six seconds
after success. The samples show very slow advance of sim stamps relative to
receive monotonic times. Determine sim clock progress, feedback transport and
loop scheduling before changing timeout. This is not proof of insufficient
physical settling or ordinary controller lag. The release CLI failure also
does not establish a transport race or guarantee a service API will repair it.

Two reported G4 attempts both reached motion; the first failed at release.
The plan's one-motion-bearing-attempt allowance therefore cannot be recorded
as 'one consumed' without a separately documented authorization. This is not
a pre-motion startup failure. G4 remains failed and cannot be retried under the
same allowance.

fixtures.json still lists named placed objects and the runner passes them to
_sync_world before _purge. Verify the resulting exact live scene/digest before
claiming the benchmark represents occupancy-only production; this review did
not establish whether downstream cleanup removes these objects. The verdict's
G4 paths are relative names outside campaign_01; fix artifact pointers to their
actual master_pack_recovery location.

Next scope should be offline accounting and handoff timebase analysis using
existing evidence, not another simulation or an increased settle window.

## Pointers

- docs/plans/placement_search_efficiency_goal.md
- docs/status/evidence/placement_search_efficiency/campaign_01/verdict.md
- docs/status/evidence/placement_search_efficiency/campaign_01/baseline_vs_optimized.json
- docs/status/evidence/placement_search_efficiency/campaign_01/g2_isolated/baseline_report.json
- docs/status/evidence/placement_search_efficiency/campaign_01/g2_fullstack_stationary/baseline_report.json
- docs/status/evidence/master_pack_recovery/2026-10-14_g3/g4_witness_02/dumps/box_01_HANDOFF_SETTLE_TIMEOUT/handoff.json
- /tmp/elfin-master-pack-baseline-g3/scripts/g3/g2_baseline_runner.py

## Historical provenance

Imported from `docs/agents/reviews/2026-10-16_campaign01-final-review.md`; original SHA-256 `7113d5c5e36aaa8df8fa3077580e7b7667cf05a96b47e28ce520f6e01cb142aa`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
