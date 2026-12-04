# 2026-10-15 -- Portal repeat experiment review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed box2_cause_taxonomy.md and the faithful replay run report. No
simulation or code changes were made. The report records slot 580 success
in 15.468 s, but status remains incomplete. This review did not independently
compare full captured scenes or edge trajectories.

Accept path-validation failure as the category for the captured -2 edges.
Do not append per-solution randomness as an established cause, exclude all
collision, or extend the category to every online attempt. The failed paths
contain collisions; target feasibility and path validity are distinct.
Successful full-route replay does not establish that it used the same portal
joint branch or the exact failed edge. A warning before a failure does not
prove simplification introduced invalidity without raw-path comparison.

Reject the proposed <5% / >=30% rule with N=10. Zero failures in ten gives
a one-sided 95% binomial upper failure bound of about 25.9%, under independent
identically distributed trials. If failure probability were 30%, 34 independent
failures would have probability about 1.67e-18. Moreover 17 candidates times
two route-level attempts is not an observed count of independent edge solves;
different goals, shared scene state and random streams invalidate that shortcut.

Use a bounded diagnostic, not a scored reliability gate. First identify one
exact failed edge, linking start, goal, attachment, ACM and scene digest to its
online -2. Preserve one raw record per invocation rather than only deduplicated
signatures. Freeze planner parameters, model, interpolation settings and
per-edge wall time. Run ten isolated repeats to test reproducibility. If online
comparison is needed, use ten matched full-stack repeats with stationary robot,
fixed scene and identical planning inputs; keep workload schedule and RNG setup
explicit. Missing RNG control is a recorded limitation, not a matching claim.

Record actual solver calls, result codes, timing, raw/simplified/postprocessed
path validity where observable, first invalid state/contact, and MoveGroup CPU
time versus wall time. Missing stage output gives cause-not-evaluated. Do not
infer safety or success rates from these pilot counts. If invalidity is already
in the raw path, inspect state/motion validation resolution and scene consistency;
if first introduced later, isolate that processing stage. Environment-related
differences do not by themselves identify CPU contention. Bounded redraw is a
policy option after classification, not a substitute for a broken validator.

## Pointers

- docs/status/evidence/master_pack_recovery/2026-10-14_g3/wave4/box2_cause_taxonomy.md
- docs/status/evidence/master_pack_recovery/2026-10-14_g3/wave4/box2_run02_faithful/run_report.json
- docs/agents/reviews/2026-10-15_1300_g3-run02-cause-review.md
