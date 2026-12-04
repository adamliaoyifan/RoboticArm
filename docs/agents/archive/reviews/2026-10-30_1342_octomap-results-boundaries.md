# 2026-10-30 -- OctoMap evaluation result boundaries

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Targeted verification only; no scoring, product edits, gate changes or task closure.
The O6/O7 thread remains open without Result. run03 O6 explicitly signs 116
groups as a scored subset with full_matrix=false and measurement_s=5256.6402.
Read-view/cache resource attribution is not_evaluated. O7 records nine normal
window exit codes of 3 and overload exit code 3, with zero startup failures.

The user's reconciliation retains 28 qualifying run01 groups, including one
integrate P95 failure. This reconciliation was not independently recomputed
here; any reuse must enumerate group IDs, input/configuration/tool provenance
and validity reasons. Neither the 116-group pass nor task execution completion
constitutes whole-product acceptance. O5 representative results remain distinct.

Interpretation boundaries for the new comparison task:

- Inverse mean integrate time is a service-capacity estimate, not measured
  sustainable end-to-end throughput. Successful 2Hz windows only establish that
  offered load and workload on this host. Overload backlog demonstrates failure
  of that tested 10Hz profile, not a universal backend ceiling.
- Frame stamp, commit/READY time and query consumption time are different.
  Map observation age is consumption time minus source observation time, not
  simply the latest commit time. Visibility delay and acquisition delay remain
  separately observable. A moving object's tracking freshness needs additional
  coverage and motion evidence.
- Outside/crossing concern the configured ULD update domain; do not confuse
  that domain with individual luggage geometry. Real-camera workload similarity
  requires measured ray/domain distributions, not intuition alone.
- O6 serial Surface and O7 concurrent Surface are separate workloads. Their
  disparity warrants stage-level evidence, not a presumed cause or a new fix
  campaign before the assigned owner closes the current report.
- x86 powersave results reported by the user do not qualify Orin deployment.

## Pointers

- `docs/agents/discuss/2026-10-29_2038_occ-o6-o7-evaluation-g1.md`
- `docs/status/evidence/occ_o6_o7_20261029/run03/o6/O6_VERDICT.json`
- `docs/status/evidence/occ_o6_o7_20261029/run03/o7/O7_VERDICT.json`
- `docs/plans/OCC_END_TO_END_BACKEND_EVALUATION_20261030.md`
