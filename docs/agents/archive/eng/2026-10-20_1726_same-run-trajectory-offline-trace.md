# 2026-10-20 -- Same-run certification to submission offline trace

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Completed the user's direct offline analysis on integration-prior-g1 from
bb238bb7; committed analysis/evidence at 89142b4f. No simulation, replay, or
product behavior changes. Coordination note lives only in the primary tree.
No matching runnable mailbox item was claimed; unrelated routed tasks were
left untouched.

r10 certification requests 1/2 and its driver transit match all 231 q/v
points exactly; time differs only by the driver's microsecond rounding.
2c itself preserved 257 driver points spanning 111.137935s, with zero final
velocity. Actual ExecuteTrajectory/FJT goals, 2c certification and complete
runtime context remain missing. The zero-wrap reconstruction exercises the
real typed construction/executor branch and preserves all trajectory fields;
it is conditional reconstruction, not capture of an actual goal.

The 2c watcher mixed callback receive time/cached clock with delayed controller
messages. Its last feedback matches the physical joint ring at 284.23s exactly
but was labelled 287.833s. Driver message-stamped evidence shows reference
fixed at the endpoint in all 79 post-result samples, within 3.82e-7 rad.
Retracted cross-run retiming, post-success reference creep and open-loop
feedback-echo inferences. JTC versioned upstream source maps feedback to state
interfaces. Physical terminal-deceleration anomaly remains unexplained.

## Verification

From /tmp/elfin-master-pack-baseline-g3, source /opt/ros/humble/setup.bash,
primary install/setup.bash and satellite install/setup.bash; run:

`/usr/bin/python3 docs/status/evidence/occ_owner_b1/gate3_aprime/offline_trace_20261020/analyze.py`

Pass: all-point q/v/t comparisons, actual typed submission branch with all-field
equality under zero-wrap assumption, integer-turn branch preserving v/a/t,
and nine relevant source/config files identical to r10's recorded committed
revision. `git diff --cached --check`: pass before commit. No live physics,
controller or success-rate test. Inputs and hashes preserved in evidence;
capture_complete=false and replay_possible=false explicitly record the gaps.

## Pointers

- Branch commit: 89142b4f (agent/eng/integration-prior-g1).
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/offline_trace_20261020/REPORT.md
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/offline_trace_20261020/result.json
- /tmp/elfin-master-pack-baseline-g3/docs/status/evidence/occ_owner_b1/gate3_aprime/HOLD_DIAG_STAGE2C.md
- docs/status/evidence/master_pack_recovery/2026-10-14_g3/gate3_aprime_r10_prior/
