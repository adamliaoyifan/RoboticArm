# O5 timing audit

The existing preparation timers, native request/response journal, execution stage
journal, raw trajectory goals, settle samples and passive FJT/joint/resource
recorder already preserve the required observed boundaries. This change extends
the existing read-only timing report rather than changing robot behavior.

Failed preparation responses now join their exact serialized request in the
single-owner driver journal. Each reports configured budget separately from
measured request-to-response wall time, union of timers and unassigned time.
Dispatch-to-terminal execution durations no longer depend on feedback availability.
Recorded planned point counts, signed joint displacement and unwrapped joint
travel remain distinct from actual host durations. Execution stage accounting
uses its explicit terminal; missing terminals stay open. Settle duration covers
only the first retained sample to an explicit stable flag, excluding prior wait.

The measurement inventory names every O5 category with a minimum-one-sample rule.
Absent retry, timeout and execution branches are `not_evaluated`, not successful
measurements. `DEADLINE_OR_CHECK_CAP` preserves the combined reason: it cannot prove
an actual timeout. Hardware switching latency is not inferred from vacuum/release
stage durations. Effective controller/limit parameters are configuration evidence;
timing samples cannot measure their values. RTF comes from retained resource samples.

Seven tests pass, including an official CLI control using raw generated ROS CDR:
a failed preparation request retains its identity and 3s unassigned time, while a
4s planned trajectory records 6s actual host execution despite missing feedback.
The fixture also preserves a 14rad joint displacement without angle wrapping.
Healthy nested interval, failed/incomplete report, explicit settling and ambiguous
bound-stop controls pass. Original product verdict and overwrite refusal remain.

All three GEN8 archived runs were re-reported without launching a ROS node or
simulator. The 3 run, 7 preparation and 4 execution accounting windows close with
exactly zero floating-point residual (`union + unassigned - wall`), against a
1 microsecond gate. This is finite accounting evidence, not a success-rate result.
There are 28 retained execution motions and 16 settling windows across seeds0/2.
Seed1 never executed: related categories remain `not_evaluated`. Historical
`bound_candidate` bundled geometry and scene work, so isolated geometry time is
also `not_evaluated`; the new root-owned `candidate_geometry` timer is recognized.

For each evaluator case, after its existing capture is flushed:

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/timing_report.py \
  --run <case-evidence-directory> --output <fresh-timing-report.json>
```

Use `summary.json` for the bounded GEN8 audit and `manifest.json` for exact commands,
revision/dirty state, artifact hashes and retained source report pointers. Full
reports remain locally durable as `seed0.json`, `seed1.json`, `seed2.json`. Their
input hashes identify the exact raw journals/messages. No historical elapsed time
or failed native branch is reconstructed from current defaults.
