# Measured return-path failure and reference capture repair

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-RETURN-PATH-REPAIR
- owner: eng/codex/gpt-6
- base_revision: d47a345f99fa2a8eee3d0c0eecbad5819731b1a5
- generation: 2
- depends_on: S2-VIEW-CYCLE-INTEGRATION

## Established trigger and boundaries

run12 actual first box completed; empty return MoveGroup candidate failed static
ULD/link3 check,383planned/0executed points,index244. All source inputs frozen and
original CDR retained. TOTG path tolerance0.1 observed; its contribution not proven.
Physical recorder false with CONTACT_STREAM_EXIT; raw driver/sensor capture complete.
No perception/margin/model/policy tuning. No blind scored rerun. Original witness
remains INCOMPLETE and a new product revision requires separate scored generation.

## Decision-complete procedure

1. Read-only native replay on domain176,installed build34 validator and exact
run12 robot URDF/SRDF/record0107 full scene/0109 planned joint states. Command:
`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/run_return_state_replay.py`.
At least one original invalid state244 and neighboring243/245 plus endpoints0/382;
repeat state244 with generated O objects omitted and static ULD omitted separately.
Archive actual native requests/responses,contact names/depths/model hashes. Original
244 must reproduce airport_container_real/elfin_link3; no-O control must preserve
that pair. Removing ULD is explanatory only, never a permitted production scene.
No contact/sample means not_evaluated; unexpected native refusal is incomplete,
not evidence of collision. One native worker,60s work cap,clean teardown<=10s.
2. Inspect original native path checking and actual MoveIt adapter configuration.
A claim that postprocessing introduces collision needs the SAME saved geometric
path valid before timing and colliding after timing,not independent random runs.
If unavailable,retain hypothesis and add exact boundary capture before changing
that behavior. Do not fit collision allowances or sampling to one passing seed.
3. Reproduce recorder expected-stop/EOF boundary through actual recorder main with
controlled process/read ports. Preserve startup and exit timing,raw contacts/pose,
terminal summary. Explicitly requested stop must exit0/capture complete when all
prior raw data are complete; unsolicited EOF must exit1/capture false. Missing
required pose/raw data remains false. One sample per case minimum,zero skips.
4. Forward explicit optional pickup recovery config in simulation runner to the
installed driver,archive exact config path/bytes/hash. Absence/zero remain disabled;
readiness must send no planning/view effects. Add behavioural command-construction
and recorder lifecycle tests to scripts/production tests with raw case receipts.
5. Any product repair must follow evidence and closest docs/tests in same commit.
Build12packages,all install checks,focused tests0fail/skip,source hashes unchanged
during gates. Installed code origins must match current build. Full-model next
three-box witness and triggered recovery are separate later dispatches; no success
claimed here from a narrowed test. S2 and overall goal remain active.

## Aggregation and capture

Finite AND mechanism conformance,not a reliability estimate. >=1sample per named
control; absent=not_evaluated. Exact code/config/model/CDR/binary hashes; current
revision and foreign dirty state archived. Failed evidence immutable before retry.

|Boundary|T1/trigger|T2 window and format|Cap|Inspection|
|---|---|---|---|---|
|exact-state replay|input model/scene/q,worker/sample/contact|one native request+response/CDR,full retained scene,URDF/SRDF+referenced meshes,worker logs|128MiB|replay result+hash manifest|
|path/timing diagnosis|same-path input and before/after result|saved polyline,timing output,scene/native request,response and names|64MiB|paired result; absent before-path=not_evaluated|
|reference EOF|requested-stop vs unexpected EOF,exit|actual recorder main inputs,raw contact/pose,callback order,summary|16MiB|pytest case receipts|
|source/config/wiring|revision,dirty,exact CLI and config|source code/config snapshot+resource hashes,build/JUnit|48MiB|build receipt+install check|

Total256MiB per finite gate,compression allowed,never delete failed runs. No new
Gazebo stack for this repair; full-model observation/physics checks wait for frozen
revision after native/capture evidence is complete.

## Generation2: preserve rejected candidates and boundedly search an alternative

Measured paired_timing01, fixed seeds1/2/3, identical retained scene/request and
same geometric path per timing pair: seed1 emits knot-valid default and zero
tolerance outputs; seed2 default timing introduces invalid sampled state while
zero's knots pass; seed3 both outputs fail. These are finite knot checks, not
continuous-before-path proof, so actual run12 postprocessing cause remains open.
Do not adopt zero tolerance or a different collision margin from this experiment.
The exact run12 failure is nonetheless established: first invalid, unexecuted
return candidate ends the entire job even though alternate valid candidates exist
on this same frozen full-model planning problem.

Extend the existing empty observation MoveGroup caller with bounded candidate
search. Keep the same goal and current live scene. Consume its existing total
num_planning_attempts as sequential single-candidate attempts under one unchanged
90s observation deadline. Retry ONLY terminal ABORTED + INVALID_MOTION_PLAN(-2)
with zero executed trajectory points. No retry for execution error, partial motion,
nonterminal/uncertain transport, missing result, or another MoveIt code. All prior
requests/results/reasons remain recorded. Success uses the same MoveGroup final
validator and execution; no collision exemption, timing modification, automatic
loaded rerouting or new production search constant. Deadline includes readiness,
recording, planning and execution; cleanup remains separate.

Before product edits, freeze tests: first success1call; invalid-empty then success
2calls with identical target and reduced remaining time; all invalid exactly
original3attempts,then original -2 refusal; expiry no next candidate; execution
error/partial motion/nonterminal no next call. Capture every goal/result/time and
reason. Use recorded full-model default-timing seed2 refusal + seed1 valid output
as labelled read-only candidate-order transport fixtures, never as new live plans.
Native same-scene geometric/timed artifacts remain independent evidence.

Retain gen1 four requested-stop/unexpected-EOF xpose-present/missing main-loop
cases and explicit recovery config freeze/forward cases. New source/native/typed
finite gate0fail/skip,all mechanism samples present and <=256MiB;12package build
and installed parity/behavior checks. Generation1 source changes adopted as dirty
owned work explicitly; no unrelated workspace edits included. Full-model new
three-box regression remains a fresh later generation,not a retry of run12.
