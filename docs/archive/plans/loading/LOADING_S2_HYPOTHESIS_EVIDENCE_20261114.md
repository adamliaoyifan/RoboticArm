# Read-only measured hypothesis review before another active-view attempt

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-HYPOTHESIS-EVIDENCE
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: 0d85ec8e9ecc772ab1cfb570f38028b3f3355dd4
- depends_on: S2-VIEW-READ-CAPTURE

Actual20 two matching refusals replay exactly from measured source CDRs. Larger
reported boxes contain the selected source points;all3/2hypotheses are compatible.
Do not filter reports by confidence,assume one physical object per report,or tune
generic perception to simulation. No live rerun before this evidence review.

Scope:evidence-local offline reader/report and role note only. No product change.
Use actual20 archived domain/view/candidate CDRs,exact source hashes;no physics
truth fed to algorithm. Full RGB-D,intrinsics,TF,candidate pool are available;
missing evaluator labels/top remain missing. Current component/top kernels may
be run as a separately labeled diagnostic recomputation,not reconstructed original
pipeline evidence. Keep module/config hashes and named node normal-tolerance20deg
override sourced from archived actual detector;no new threshold selection.

## Decision-complete evidence gate

One finite descriptive campaign,not a motion/reliability qualification. Command:
production/run.sh /usr/bin/python3 hypothesis_evidence/review.py. Fresh output
run01 only. Required evidence coverage AND (not favorable algorithm verdict):

1. All5 actual reported bbox hypotheses across2post-view acquisitions evaluated
   by unchanged ComponentConfig ROI path;record reasons,coverage,seed,counts,
   input/digest/TF/camera metadata. Also evaluate2actual selected instance-region
   paths separately. These paths are not assumed interchangeable.
2. For each passing component,run unchanged dynamic-top kernel with exact actual
   optical/world transform and named live20deg normal override. Save masks and
   diagnostic top geometry/plane outputs. Rejected component has no geometry and
   is explicitly not_evaluated downstream;do not score rejection as proof that a
   candidate is not a physical box. Overlap comparison only where both masks exist.
3. Reproduce2actual association verdicts from existing exact replay artifacts and
   measure bbox overlap/containment. Zero valid cases for a metric=>not_evaluated.
4. Construct2explicit hypothetical interpretations of the same planar RGB-D:
   one physical face with duplicate proposals vs2touching coplanar indistinguishable
   faces sharing a larger proposal. Keep observations/proposals identical,truth
   interpretation outside algorithm. Demonstrate whether observations alone can
   distinguish them. This is an observability counterexample,not a real frequency
   or claim about actual20physical objects. No truth used in matching.
5. Hash-check all consumed actual CDRs and current algorithm modules against their
   archived20 source bytes. Record command/revision/dirty/config/count/timing,
   module origins and input/output hashes. Report observed mechanisms,remaining
   hypotheses and admissible next choices separately. No success-rate claims.

Require>=5bbox,2selected-mask,2association and2interpretation records. Missing
required inputs=>incomplete/not_evaluated,not implicit pass. Each accepted
component produces actual mask/top outcome;nonempty geometry minimum>=1case or
explicitly not_evaluated,not a qualification failure. Output<=64MiB,compressed
arrays,one-case-stage dumps. Preserve failures before changing reader/retest.
No changes to the artifact being evaluated,even if result is inconvenient.

|Boundary|T1|T2/window|Budget/inspection|
|---|---|---|---|
|actual view/domain|stamp/frame,digest,hash,counts|lossless original CDR references;one2view failed case|read-only originals;review.py|
|component/top|config,reason,count,time|depth/region/component/TF plus output JSON/mask;one hypothesis|8MiB/case,64MiB unit;run01|
|observability|input hash,interpretation,verdict|identical constructed arrays and separately named interpretations|1MiB;run01|

Close this evidence task at frozen base commit with report;do not claim recovery
or relax conditional unique matching. Any proposed new object-level identity
mechanism needs its own explicit design/acceptance discussion. Full parent still
requires O recovery,G/O lifecycle,mixed sources,compact deepest stacking/outward,
independent Atlas/route evaluation and real ULD/hardware qualification.
