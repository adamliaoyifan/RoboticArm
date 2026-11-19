# Packing search coverage and bounded improvement

User approved implementation on2026-11-19. Parent PACKING-SEARCH-20261119;
engineering owner eng/codex/gpt-6, subtask COVERAGE generation1, base9bcdaa8d.
The preceding conversation's approved plan is implemented in this order.

## Objective and invariants

Within unchanged current-box measured inputs, geometry/support/envelope rules,
8 placement /16 native default limits and300s preparation watchdog: give floor
depth regions bounded opportunities, retain a certified solution, then improve it
within one additional regional sweep and half the remaining search time. Keep
final validation time reserved. No future sequence/catalog, Atlas hard rejection,
new ROS IDL, additional post-place motions or native search parallelism.

Distinct owners: proposal/geometry; request schedule and credits; native planning;
incumbent and latest-map finalization; ROS request/RPC/evidence lifetime.
Common region width is max(current measured horizontal dimensions). Floor first;
regions deep to shallow per sweep; one native candidate per regional turn, bounded
rejected/producer work per yield. Original poses compete without waiting for all
frontier work. Rotate orientations/lateral positions/contacts without atomic groups
consuming a whole cap. Pose identity, not source slot name, charges placement caps.
Preserve80/20 floor/upper time and reserve ceil20% discrete credits for upper when
present; unused shares transfer, consumed work never resets. Every end reason
distinguishes time/caps/exhaustion/cancel/input invalidation and reports pending work.

Incumbent retains plan,candidate,scene/attachment identity and certification. Only
a fully certified strictly better solution replaces it. Failure or improvement
expiry retains it; cancellation and latest-map failure do not authorize stale plans.
Certified layout order: floor/support,depth region,largest known-free axis-aligned
rectangle,opening-connected known-free area,fragments,adjacency/expansion,stable ties.
New shape scores run only on certified solutions, not every nominal proposal.

## Engineering gates

A: preserve frozen original3 trace/input identities; reproduce exact early-exit
mechanism offline, distinguishing remaining budget from actual unfinished RPCs.
B: controlled-clock behavioral tests cover deep refusal/shallow success, alternate
heading/lateral positions, zero-seed online success, bounded rejected work,
unattempted regions, layer handoff, native/slot/branch/time caps before expensive
work, cancellation and exact cursor continuation. Admission-refused scene builds=0.
C: test incumbent retention/replacement, later failure, optimization expiry, stale
map refusal, cached recertification, unknown cells, fragmented and narrow free
regions. No future observations or truth enter production. Retained heavyweight
scenes bounded by active candidate plus incumbent, not tried count.
D: run affected suites and previous complete offline gate; collect=execute,
zero failure/error/unexpected skip. Build exit0, no concurrent source drift,
all installed entries/imports match, retired IDL absent. Preserve failure output
before reruns. Commit only owned changes; freeze actual independent dirty bytes.
Evidence root docs/status/evidence/packing_search_coverage/20261119/.

## Evaluation procedure and decision

After engineering gates, generate new exact commands.json,evaluator_contract.json,
build receipt,source/dirty archive and hash inventory using existing production
rehearsal.py,qualification_campaign.py,timing_report.py and packing_search_report.py.
Never reuse earlier output directories or modify scored implementation. Claude
test/claude/glm-5.3 is the read-only evaluator. Freeze plan revision before dispatch.
Exclusive simulation; readiness600s plus cleanup90s; pre-scoring failure consumes
no seed. Source repair leaves scoring and requires new freeze.

First original3 using archived GEN6 profile once: exactly3 completed boxes,
THREE_BOX_PASS, capture_complete=true,missing=[],residuals_after=[],frozen drift=0.
Only after that pass: original GEN8 seed0/1/2 sequences, each once, cap10; no sequence
regeneration or reordering. Mixed functional gate each completed>=3; boxes4..10
exploratory. AND across specified units requires100% finite completion, not a
population reliability estimate. No retry until success. A failed case preserves
evidence and stops its execution; subsequent independent declared seeds follow
the owner contract only. Capacity beyond10 is not established by reaching10.

Capture uses existing failure-window gate: required topics pre10s/post5s,maxgap1s,
32GiB/case,20GiB free reserve; four cases at most128GiB. T1 includes request/map,
candidate/branch ids,credits/cursors/terminal reason,stage intervals. T2 preserves
lossless request/domain/map/scene/native calls and response; T3 is failure-only.
Keep prediction separate from observed occupancy and evaluation truth. Missing
decisive bytes =>not_evaluated. No source/config/tool edits by evaluator.

Report each box preparation/execution/return/observation, map/contact/bind/admission/
scene/Atlas/local/connect/time-parameterization/certification/finalization, first
solution/improvement time, selection and region coverage, floor usage/first stack/
support/gaps,stop cause/outstanding calls. Interval unions, explicit unattributed
time; zero applicable samples=>not_evaluated. Timing is measured, no invented SLA.
Compare schedule-only and complete policy offline on identical frozen inputs;
live density/capacity claims require comparable actual completed sequences.

## Prevention

Update placement architecture and existing regression-closure skill. Tests protect
search coverage rather than private names: pauses are not exhaustion; hints are
not infeasibility; incumbent belongs to its candidate; every cap has one owner;
functionality/layout/speed/capacity have separate verdicts. No second solver or
parallel policy implementation remains after the migration.
