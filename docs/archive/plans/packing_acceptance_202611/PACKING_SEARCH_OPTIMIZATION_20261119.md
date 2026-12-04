# O packing search optimization: approved objectives and execution

User approved implementation 2026-11-19. Base163db8e8 plus archived initial dirty
content; historical baseline is GEN8 actual receipts, not today's source.
Evidence root: docs/status/evidence/packing_search_optimization/20261119/.
No goal is completed by dispatch or by running a test without its expected result.

## Overall objective and frozen choices

Within the existing preparation budget (approximately300s), unchanged safety
geometry/support/release/motion limits, remove wasted search work and give robust
deep floor placements actual search opportunity. Measured current-box inputs only;
future sequence and catalog belong exclusively to generator/evaluator.

- G1: one NEW original three-box run completes3/3 through production verification.
- G2: fresh mixed seeds0/1/2 EACH complete at least their first3 boxes. No pooled count.
- G3: each mixed run continues to10, reporting completed prefix, floor footprint,
  first stack, support/gaps/timing and stop. Ten completions are exploration, not gate.
- G4: complete joinable time/evidence ledgers; unassigned intervals explicit.
- G5: same global budget, no safety relaxation or future data.
- Floor share80%, upper fallback20% of search time AFTER existing certification
  reserve; early finite-domain exhaustion permits early fallback; absent upper work
  returns unused time to floor. Upper adoption while floor pending explicitly records
  floor_search_incomplete. Unknown/timeout never establishes full or unreachable.
- Carry/trajectory behavior unchanged this round; measurement and follow-up only.
- Three30-box explorations require review of ten-box results and are NOT dispatched.
- Finite functional cases, not population reliability. No claim of optimum/capacity.

## Independent implementation units and ownership

All engineering owners codex/gpt-6 responsibility pool, concrete IDs below. Each
owns implementation, meaningful behavioral tests, scoped commit and role note.
No shared write to preparation.py except root. All claims use lifecycle helpers.

### O1 EVIDENCE (codex-evidence)

Own placement_admission.py diagnostics and new focused replay/evidence modules,
tests/scripts. Do not edit preparation.py,candidates.py,planner.py,prepare_node.py.
Record actual box/envelope transform and dimensions, observed hull descriptor,
map identity, grasp/geometry digest, settled/release poses and margins. Content
address large shared inputs; no new ROS IDL. Produce seven GEN8 request inventory;
missing historic input is not_evaluated, never reconstructed from today's defaults.
KR: new admission replay parity100%; no missing necessary identities; candidate
and branch ledgers distinct; negative controls for missing transform/wrong map,
double rotation/release-settled mixup. Plots consume exact inputs or mark unknown.
Tests use actual BoundPlacementAdmission/SelectedPoseAdmission and replay CLI;
healthy parity and named negatives, preserve outputs under evidence/O1.

### O2 EARLY-ADMISSION (codex root)

Split pure measured grasp/waypoint geometry from phase scene materialization.
Run SAME production admission before scenes; materialize only admitted candidates.
KR: rejected branches build0 scenes, old/new decisions/reasons equal for all
reconstructible inputs; accepted scenes semantically equal;0 foreign-object/ACM
or source snapshot mutations. Timeout/cancel/map/ownership controls pass.
Fixed work replay must reduce scene calls and paired median rejected-batch time.
No mutable scene sharing or new complex scene cache in this iteration.

### O3 FRONTIER (codex-frontier)

Own new frontier/ranking module and focused tests; may edit task_slots.py only
if necessary after coordination. Do not edit candidates.py/preparation.py/planner.py.
API receives measured placements, actual geometry, admission/map, current-box dims;
returns proposals/order, never motion permission. Erode observed hull by exact
bound envelope incl release/offset; obstacle/free/support checks use existing core.
Boundary proposals augment retained finite-domain candidates, never eliminate an
alternate grasp based on a provisional envelope. Floor/depth-region/compactness
lexicographic. Common region width=max measured horizontal projections across
2 orientations. Centre ordinary candidate, no magic fallback. Within-region
compare remaining known-free connectivity, boundary/neighbor contact, stable tie.
KR: feasible next-deep proposals attempted before centre; transformed/grid-origin,
box/grasp-offset tests; no constants learned from historical box/frontier coordinates.
Native full-chain certification remains required; changed layout reobserved live.
Preserve old pool continuation. Tests prove boundary/ordering and no safety bypass.

### O4 CONTACT (codex-contact) and SCHEDULING (codex root)

Contact owner owns new contact-search cache module/tests and candidates.py ONLY
propose_contact/propose_contacts/_propose_contact portion; root owns remaining file.
Request-local exact-input caching of immutable domain/model/yaw/centre predicates;
separate reusable domain geometry from target ordering; no angle quantization or
quality-evidence fabrication. KR: identical key computes at most once; exact proposal
semantics on holes/tilt/edge/unknown; lower repeated work and paired median on large.
Expose explicit cache parameter, root wires request scope. Preserve checked-centre
work semantics and report actual computations/hits separately.
Root implements resumable work cursor with failure/rejection scheduling opportunities,
80/20 budgets above, same global deadline and candidate/branch caps. Slow/rejected
work must yield without requiring a successful candidate; no reset of budget/cursor.
Map change cancels old continuation. Tests controlled clock and native port deadlines.

### O5 TIMING (codex root)

Reuse existing stage/driver/native/FJT recorder and timing report. Cover map,
proposal,contact,geometry,admission,scene,IK,local,carry,parameterization,certification;
execution per-leg plan/actual, joints/winding/vertices,RTF,vacuum/release,observation,
convergence,return/retry. Interval union plus unassigned equals wall within timestamp
precision; no nested double sum. Every actual timeout has first-boundary evidence;
unreached timeout branch not_evaluated. No motion behavior changes.

### O6 INTEGRATION (codex root); independent EVAL (claude/glm-5.3)

Depends on engineering passing. Run affected behavioral tests/build/install parity,
freeze new artifact, rehearse, then dispatch exact read-only evaluator contract.
Claude cannot edit source/tests/tools/config/thresholds and cannot retry scored cases.
Source drift/execution/capture failure stops campaign; bounded search/observation
stops preserve failed product gate even if owner completes declared list.
Codex consolidates OKR machine summary, plots, time/replay/build evidence, role note,
updates nearest architecture/comments and existing regression-closure skill with
verified behaviors. No parallel rule tree/private-name tests.

## Experiments and acceptance procedure

Offline arms: original; early-admission only; frontier+scheduling only; both;
both+contact cache. Freeze identical seven GEN8 preparation inputs (3/1/3), actual
geometry/map/start joints, budgets/config. Incomplete archives explicitly excluded
from numeric comparison with missing list. One semantic replay/case. Timing-only
microbenchmarks three paired repetitions alternating order; report median/range,
complete equal work, not speed due to earlier timeout. Required improvement ratio<1
for affected rejected-scene/contact workloads; structural counts remain primary.
Controls and failures saved before another attempt; native deep candidate validation
on measured inputs before live, no GT-shifted map fed to production.

Use production/run.sh environment, build.sh --evidence <new>, check_install.py;
record exact argv and outputs before freeze. Local tests via /usr/bin/python3 -m
pytest affected test files, exit0,0failed/error/skip; expected collection stored.
Offline controls use official CLI when changed, with healthy and named negative cases.

Production environment inherits GEN8 O/RGB-D observer,domain7,full S20,profile,
semantic dependency identity, safety/controller parameters and sequence generator.
Fresh worlds: original3box once then mixed seeds0/1/2 once each capped10, original
30-sequence prefix (five IDs x6 originally); future input inaccessible to planner.
Per-case existing27600s outer/27000s driver bounds retained, no artificial latency
bar. Startup rehearsal600s+90s cleanup per existing policy; no product retry.
Run only through qualification_campaign.py --contract <frozen> --control <owned>
--output <fresh> --result-json <fresh>; child argv compiled and frozen before dispatch.
One owner signals/tears down. Evaluator writes Result and StopAck; no further runs.

Evidence budgets inherited32GiB/case,128GiB/batch +20GiB free reserve; original3box
and mixed3cases may be separate serial batches. Capture health preflight mandatory.
Stage T1 identity/reason/start/end always; T2 on failed stage includes exact upstream
request, response, map/hull, grasp/envelope, native scene/path/certification and raw
sensor/TF/joints; T3 only localized unexplained module in separately labelled debug.
Actual per-topic failure window>=10s before/>=5s after/maxgap1s; clock brackets<=1s.
Keep compressed raw inputs/hash manifest, replay command, dimensions/frames, missing
list; never overwrite original artifacts or teardown before required flush. GT
reference is separate, cannot be an online input. RGB passive context nearest
retained inclusive67ms/earlier tie; all other joins exact. Sparse contact before
execution not_evaluated, not collision-free. Failed capture blocks further cases.

## Dispatch and version rules

Plan committed before task claims, exact revision in every thread. Initial dirty
archive and source hash manifest retained. Subtask contracts bound to this plan;
updates after claim require new generation. Root integrates independent modules,
adds exact replay/native commands to frozen evaluation contract before scoring.
Claude dispatch_ready remains no until all preflight gates pass. No unrelated
legacy/hardware/G/Livox/Atlas debt included in product gate.
