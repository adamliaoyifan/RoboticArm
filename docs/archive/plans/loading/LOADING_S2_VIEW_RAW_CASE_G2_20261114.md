# Exact consumed-input three-acquisition dropout matrix, generation2

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RAW-CASE
- generation: 2
- owner: eng/codex/gpt-6
- base_revision: 63dba44c691759a5295d53acf3ec3b822380d13f
- depends_on: S2-TRIGGERED-VIEW,S2-VIEW-READ-CAPTURE

Original gen1 run14 replay remains incomplete because its first exact TF bracket
was not captured. Do not reconstruct/extrapolate it. Exact consumed-input capture
has since been repaired and actual21qualifies2complete selected inputs plus actual15
one input. Replace the unrecoverable gen1 input workload in this higher generation;
no retrospective change to old verdicts. This offline experiment completes the
same3controls x7cases,not another live attempt or new production behavior.

## Frozen inputs and boundaries

Use exactly o_raw_acquisition_15/suction_inputs/case-000, o_triggered_view_21/
suction_inputs/case-000 andcase-001. Integer stamps,instance/generation,top labels,
region,raw depth,intrinsics,actual consumed optical_to_world and contact model
come from those immutable records. Find exact stamp-bound detection/domain CDRs
in the corresponding driver archives,check hashes and source schema. No later TF
or image substitution. Input21case000 already includes declared simulated dropout:
label this fact;unmodified control means unchanged recorded consumed input,not a
healthy original sensor observation.3acquisitions are not3independent boxes or
real uncertainty samples. Other two controls are healthy observed inputs.

Keep gen1 numeric parity (basis tolerance1e-10,support byte equality,exact grid)
and six diagnostic patterns pitch32/48px xside8/16/24px. Only depth values within
captured region are zeroed. Preserve frame/detection/mask/model/actual TF context.
Use current production ComponentConfig defaults,DynamicTopConfig normal20deg,
evaluator/contact/observation/view functions. Reuse original run04/replay.py's
run_case helper byte-for-byte. Exact captured region is the component mask input;
original node mask-vs-bbox branch was not separately captured. Measure recomputed
control parity,never infer it;this is a boundary experiment,not full detector
RGB/segmentation replay. No observed or predicted support filling.

## Acceptance and exact procedure

One finite AND over21case outputs,no success probability/latency claim. Need3/3
unmodified recomputed controls basis<=1e-10,support bytes/grid/origin equal;record
full digest equality separately and require it too.21/21complete stage outputs,
input/output arrays,all declared config/source/command/time/hash artifacts;any
exception/capture missing/source drift fails. An early component/top refusal of
an injected case is a valid measured stage result,not an observation need.
At least1actual unresolved contact with CONDITIONAL_OBSERVATION_NEED and>=1
camera proposal,or readiness=not_evaluated. Views here are not native certified.
Actual full recovery21 and nominalthreebox14 retain separate scope.

Before case processing verify installed module origins and source bytes,archive
used algorithm/helper files and original input CDR/NPZ/JSON hashes. Freeze plan
hash,revision,foreign dirty list. Exact command:
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/view_raw_case_g2/replay.py run01
Fresh output only;first diagnostic defect preserved before numbered followup.
Current build52/check241 is prerequisite;no rebuild/source edit in this read-only
unit. Source hashes before/after identical. Own no simulator/native worker here.

T1: revision/dirty/imports/hash/stamp/stage/reason/workcounts/timing. T2: exact3
selected record/arrays and stamp-bound detection/domain/depth CDRs;percase depth,
component/plane/height/label outputs,domain/view CDR and contact/need/view-proposals.
Caps original16MiB/acquisition,8MiB/case,320MiB/run/640MiB characterization;elapsed
<=20minutes. Missing required fields=not_evaluated. Preserve failures and sources,
close scope with role/Result only if all predeclared gates actually pass.
