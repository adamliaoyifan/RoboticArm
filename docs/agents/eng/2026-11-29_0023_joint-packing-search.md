# 2026-11-29 -- Joint packing search implementation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: JOINT-PACKING-SEARCH-20261128
- subtask: M0-M7
- base_revision: 6ec699e21cad8856b559fad1ce5a4926cea639dc
- started_at: 2026-11-28T23:44:13+08:00
- completed_at: n/a

## Summary

Implementing the user-approved baseline merge, staged local search, request-local
sharing, cross-candidate scheduling and safe skip/accounting plan. The user
authorized continuous autonomous work until 2026-11-29 09:10 +08:00. Production
remains legacy until the stated acceptance gates pass.

## Requirement

M0 through M7 in the user's implementation instruction are the accepted scope.
Do not weaken geometry, support, unknown handling or execution barriers. Keep
legacy wire compatibility, raw branch winding, exact result provenance and one
request budget. Preserve verified partial branches and certified incumbents;
timeouts and resource exhaustion are incomplete search, not infeasibility.
Only actual complete cycles and the fixed-sequence count/utilization gate can
establish capacity benefit. Offline-only or missing mechanism samples remain
not_evaluated.

## Changed

- M0 audit commit `281104a3e6e7eec25223ee1800fca86fa9a9f98a` imports nine empty
  build discovery boundaries and an additive baseline note. All 95 other dirty
  inventory entries remain in the original worktree.
- Original tracked/index diffs, per-file hashes and include/retain decisions
  were preserved before edits. No original evidence or verdict was rewritten.

## Verification

- First sandbox build stopped after CMake configure with no remaining child;
  interrupted after preserving logs. No source drift.
- Same source outside sandbox: 17 packages built, 163.51 s; installed checker
  passed 305 checks; four semantic asset links and 137 files verified.
- First installed regression: 163 passed, one skipped, one missing test-helper
  import. No product failure established; driver now adds test-only fixture
  directories and independently verifies imported package origins.
- The `/tmp` worktree then disappeared (confirmed from host and sandbox; cause
  unknown). Rebuilding the same commit in the primary workspace's ignored
  `build/agent-worktrees/` directory; prior build/verification records retained.

## Result

M0 complete: master fast-forwarded to 281104a3 with backup references; feature
branch isolated. Baseline rebuilt in persistent worktree: 164 passed, one skip.
M1 callable-stage extraction and typed records committed at 042ad8ed. Installed
check: 308 passed. Native full-plan positive: one passed, six certified legs.
Final offline regression: 169 passed, one skipped. Seven parity cases match
exactly using identical frozen CDR input fixtures. Initial parity generation
differed because CDR padding bytes were regenerated; initial new context fixture
had inconsistent identity. Both failed records retained; fixture inputs repaired
without weakening product validation. M2 at a8b29e0f adds the shared native phase core and adapter. Final build is
clean; 309 installed checks, 88 offline controls, two phase-native controls and
eight legacy-native controls passed. Controlled timeout retains a branch that
then receives a full independent native certificate. Earlier missing-include
and shadowed-clock failures remain preserved with their fixes. M3 at e98a3b53 adds request-local exact sharing, running consumer coalescing,
phase/connection adapters, invalidation and pinned memory boundaries. Final
installed controls: 104 passed, 313 import/asset checks, one native two-placement
case with two full certificates. Raw RPC counts prove PICK=1, PLACE=2, connection=3,
certification=2; exactly two shared calls saved. Legacy seven-case frozen replay
remains identical. This is mechanism evidence, not performance/capacity benefit.
M4-M7 pending; performance and capacity benefits remain not_evaluated.

## Pointers

- `docs/agents/discuss/2026-11-28_2344_joint-packing-search-m0.md`
- `docs/status/evidence/joint_packing_search/20261128/WORK_WINDOW.json`
- `docs/status/evidence/joint_packing_search/20261128/m0_inventory/`
- `docs/status/evidence/joint_packing_search/20261128/m0_workspace_loss.json`
- `docs/status/evidence/joint_packing_search/20261128/installed_pytest.py`

## M4 continuation

Implemented configuration-selected legacy/shared/joint modes (legacy default), resumable native work boundaries, SearchSchedule regional dispatch/full allowances, partial seed progress, retained certified layout entries, original RPC provenance and bounded request state. Installed final M4 controls: 253 passed, 10 skipped; 320 install checks; seven exact legacy frozen replays; joint and shared native multi-placement controls each pass with two full certificates. All failed intermediate generations remain under the existing evidence tree. Performance and capacity remain not_evaluated. See `docs/status/evidence/joint_packing_search/20261128/m4_summary.json`.

M5 implementation: shared explicit safe-skip action, retained-owner held recovery,
current-scene three-leg native certification/dispatch, confirmed feeder removal,
and noncontinuous arrival receipts. Installed249 controls pass; native5 controls
pass with synthetic controller. Physical held return/release remains unqualified
until M7 live positive. Original test failures and numeric-boundary repair retained
in m5_summary.json; no performance or capacity claim.


## M6 continuation at 2026-11-29 03:12 +08

Installed combined regression at269c2c6a:542 passed,10 skipped. Archived input
index retains12 successful/failed preparation cases by original hashes, without
copying repeated scene payloads or substituting missing defaults. A/B/C native
replay is running five alternating rounds over three declared two-candidate
prefixes; this is admitted-candidate scope, not full preparation coverage.
Every attempt remains captured. No performance conclusion yet. Archive-derived
mesh queries exposed NumPy integer identity handling; exact scalar conversion
now preserves uint64 and signed zero (c8946212), with behavioural controls.

Three balanced30-box workloads (seeds0/1/2) and exact spawn random draws are
frozen under m6_workloads01. Pending source changes isolate each live run's
proposal cache, add explicit non-scored loaded-action cancellation controls,
and extend the existing failure/reference auditors to join each skip's original
window and actual feeder removal evidence. These edits are not yet installed;
installation remains frozen while the benchmark runs. Physical held recovery,
all M7 closed loops and capacity benefit remain not_evaluated.


M6 capture-capacity finding: installed public stage/pin control with five tiny
synthetic identities saved four and refused the fifth (m6_capture_limit_baseline01,
2.4ms, no native calls). The default selected-input store therefore cannot support
this30-box evidence workload. Pending repair freezes explicit per-run storage
limits from declared arrivals/view/replan counts, records the detector-consumed
hash, retains selected files without eviction, and keeps the original direct-call
defaults. The planned30-box/four-view profile yields150 identities and five stamps
per identity. New installed behavioural controls are pending the benchmark's
completion. This is evidence capacity, not a sensing or safety-threshold change.

## M6 measured dispatch correction at 2026-11-29 04:06 +08

Frozen269c replay completed45 attempts across three declared two-candidate
prefixes, five alternating A/B/C rounds. The first owner stopped after42 rows;
remaining3 never-started rows continued with verified identical installed/script
and native hashes, no completed attempt retried. C failed one seed0:0 attempt
and was slower in this limited sample; no performance/capacity benefit established.
The failed C trace retains six registered calls with no RPC submission and
CANCELLED_OR_DEADLINE diagnostics despite ample request time.

Controlled installed-clock probe m6_dispatch_deadline_before.json and failed
behavioral test m6_deadline_before01 prove a .2s native allowance was also used
as transport deadline: .3s serialization expires before submission. Corrected
scheduler keeps the existing request/layer deadline, with native allowance
enforced by each backend and explicit2s certification cap. After-probe keeps
the full.2s solver budget at request wall1.35/10. No deadline extension or
safety change. m6d_build01 passes17packages;42-module installed regression and
all original fixed route witness replay are running. Earlier timed generation
is retained and cannot establish final corrected-build performance.

M6 checkpoint04:13+08: correctionbbe6e99f, evidence/control integration41cf499d,
qualification report512c0d6e committed. m6d_offline03:741passed10skipped;329
installed checks; exact seven-case legacy parity;109 original fixed path
verdicts and9endpointFK checks pass. Original callback-warning test failure
retained: actual warning reachedstderr while rootcaplog missed it; test now
attaches its handler to the named service logger and uses installed detector.
Focused13pass, full741pass. Real archived candidate pair[2,6] sharesPICK
andconnections inB/C;each2completecertificates;rawPICK1 PLACE2.
Full archived candidate/request matrix remainsnot_evaluated.45earlier-prefix
attempts remain originalgeneration, joint/legacywall1.556 withonejointmiss.
Final corrected-build performance and all physical/capacitygates remainpending.

M7 checkpoint05:17+08: frozen512c A/C single cycles pass1/1 each, complete
capture/clean teardown; no capacity or speed claim. Original3_A capture failed
at pose23 native exit-11 before any completed box. Preserved failure, no scored
retry. Applied elfin-regression-closure skill; changed collector/judge in
isolated worktree26c4b341. Behavioral controls63+14(overlap6), officialjudge8,
native120sample control pass; originalarchive remainsrejected. Underlyingnative
crashcause unproven; persistenttransport removesrepeatedoneshotsandretains
futurestderr. Newbuild m7g3_build02/install m7g3_install01 ready; nextgeneration
frozenlive requiresnon-scoredcapture rehearsal beforefunctional qualification.

M7 follow-up05:34+08: both contract_g4 A/C unscored capture rehearsals pass
ENTRY_SURVEY_COMPLETE, reference auditPASS, no residuals. Freshworktreevendor
startupfailure remainscontract_g3; exactsameexternalassets linkedandfrozen.
No g4 scoredunit started. Single-C peakunderreported202bytes triggeredactual
controlled-clock probe: repeatedincompleteattemptmetadata couldexceedresource
limitwithoutreason. Fixedc5bd2b14, duplicateattemptnowSESSION_RESOURCE_LIMIT,
originalbackendcallcount1andproducerretained, peakcoverscurrent. Samefitdecision
usesonegraphtraversaluntilaneviction. Installed44moduleregression757pass10skip;
firsttestinvocationhadwrongfilenames/nocollectionandisretained. Nativegetter
instrumentationcompleted2PLAN_READY(1certificateeach),15.10sgetter/205.12stotal;
mechanismscript's2certificatescriterionfalse, originalpassingM6sampleunchanged.
Nooverallperformancebenefitclaim. Original512cfrozenworktreenowdetached;same
bytesretained. FeaturebranchlocallyFFtoc5bd2b14inrepairworktree; no push.

M7 checkpoint06:10+08: 8e34ab32 adds measured startup history repair after
contract_g5 C prehistory refusal. Original zero-row SQLite/per-topic absence
prevents identifying field missingstream; controlledclock late-topic/earlygaps
both fail oldfixedwindow. Currentwindow withunchanged16s/1sgap/freshness rules,
per-topic finalcoverage andownedfailure diagnosticflush pass50controls/8CLI.
Native/product modules unchanged:411modulehashes and9native hashcomparisons
match757pass10skip/native2+1+1. Currentfiveinvariants20casesallpassreceipt
m7g6_five_invariants01.json. Master281104a3unchanged, feature8e34ab32.

Both g6 A/C rehearsals pass. g6singleA static-scene readiness fails before
anydriver/spawn/Prepare; bootstrapjournalonlyatlas_activation/search_configuration.
Both independentdriver andscenemanager getsceneRPCs timeout, whilecontroller/map
queriesreply. Causeunknown. Extra read-only non-scored diagnostic passeswith
fullstaticobjects. Sameartifactg7 continuation eligible underAGENTSzero-preunit
budget rule; alloriginalfailures retained (m7g7_continuation_receipt.json).
Functionalqueue m7g7_functional_queue01 currently single_A prepareactive,
firstnativecompletecertificatevalid aroundpreparation350s. No finalplanreturnyet.
CoordinatoronlyPID3532591 isSIGSTOP-paused for between-world fixed-witness
verification; activeAowner/Gazebo/controller/budgetclockcontinueuntouched.
AfterAownerFINISHEDandclean, runfinal109-fixedwitnessreplaydomain176with
ROS_LOCALHOST_ONLY=1, thenresumeexactcoordinatorPIDfromm7g7_queue_pause01.json.
Neverleavecoordinatorpausedatdelivery. Hardstop01:10UTC/09:10+08 unchanged.

## Checkpoint -- 2026-11-29 06:47 -- codex/gpt-6

Final8e34ab32 A/C single-box both FULL_CYCLE_PASS1/1, complete capture/reference/cleanup. Final installed109 fixed-witness and9FK checks pass; original3_A running. Original dirty-file preservation audit now finds101/104 same bytes or symlink target; OPEN.md changed only for task coordination. Two original dirty historical g12/claude_review files have disappeared from primary paths (cause unknown). Their exact initial bytes were reconstructed from initialHEAD+savedpatch into m7_preserved_initial_bytes01 and both SHA256 match initial inventory. Current primary paths were not overwritten/restored; initial state remains recoverable. See m7_original_workspace_preservation_summary01.json.

## Checkpoint -- 2026-11-29 08:15 -- codex/gpt-6

C original3 currently2/3, box3 preparing; final singleA/C and original3A passed. Found official timing_report omission of phase and connection_check RPCs. Isolated 562KB copy of existing production reporters at m7_reporter_draft01/production; active8e source/install unchanged. Exact original20 phase/check RPC replay counted0 before,20 after with no native missing;15 native responses carry partial witnesses. Preserved initial fixture error, four true omission failures, and first draft real-terminal schema failure. Correct phase terminal now separates native reported branches from caller-admitted branches and keeps missing completion unknown.23 focused controls pass (after03.xml); consumer request events vs distinct IDs/pairs and incumbent event semantics explicit. Four files in pending_integration.json MUST be applied to feature only after ALL live owners finish, then rerun focused tests and commit with nearby final documentation. These small read-only reporter tests ran during C3; three-box timing is descriptive, not an equal-resource speed benchmark.

## Pause checkpoint -- 2026-11-29 08:32 -- codex/gpt-6

User requested waiting for the current round and then pausing. original3_C finished normally at 00:28:36 UTC: 2 loaded, 1 safely skipped before pickup, 0 faults. Box 3 preparation was refused with PREPARE:CANCELLED_OR_DEADLINE after 1203.816 s stage wall time; safe skip completed with empty/pickup-clear/removal receipts. Driver BOX_SEQUENCE_PROCESSED_WITH_SKIPS, owner INCOMPLETE: the required 3/3 gate FAILED. Capture and failure window are complete, teardown has no residual processes. Coordinator exited; no following skip or capacity cases were started. Final frozen source remains clean at 8e34ab32. A/C singles passed 1/1 each; original3_A passed 3/3, original3_C only 2/3. No capacity improvement or general performance improvement is established.

Evidence: m7g7_live_pause_final01.json (independent ledger and volume), m7g7_search_metrics_3C_final01.json (1171 original native calls, 39 phase calls), m7_all_attempts_pause_final01.json, pause_after_current_round_final01.json. C loaded artifact volume .110 m3, true-hull utilization .026039593794173; skipped volume is excluded. Timing remains descriptive. No cause beyond the observed preparation deadline is proven.

Task is PAUSED by user, not complete. M6/M7 remain unaccepted. Isolated reporter draft with 23 passing controls and original-CDR replay remains unapplied/uncommitted; this pause instruction supersedes the earlier checkpoint instruction to integrate after owners finish. Physical held-return qualification, declared skip control matrix and six capacity runs remain unstarted. Resume only on user instruction; preserve this frozen failure and create a new generation before any scored artifact changes.

## Checkpoint -- 2026-11-29 08:50+0800 -- codex/gpt-6

Read-only user timing question; implementation remains PAUSED. Scanned151 retained historical driver manifests outside engineering/offline/control and the current campaign,50 completed cycles. Minimum recorded cycle242.161s is certreserve product5219d090 seed2 first inch20 box: prepare69.870/execute153.646/return15.661 plus spawn/gaps2.984s, root capture complete. Same historical original3 box2 completed in312.735s (phase sum309.731), within a THREE_BOX_PASS case. These differ in workload/strategy from current C and do not establish an equal-condition speed ratio.

Current C3 preparation: first two first-certified193.087/251.682s, subsequent improvement501.083/472.158s. Third has no recorded certificate;1876 scene materializations consume541.626s and1876 prefilters529.299s;27 actual native calls. Source builds scenes before prefilter and may loop over rejected proposals before generator yields back to the joint scheduler. That mechanism explains the measured front-end cost; starvation of a feasible alternative remains unproven. Stage unions are nested and not summed as total. Separate cache-only overhead not evaluated. Evidence: docs/status/evidence/joint_packing_search/20261128/historical_fastest_and_C_cost_question01.json. No new simulation, product edit or integration.

## Checkpoint -- 2026-11-29 09:02+0800 -- codex/gpt-6

Read-only build/physics timing clarification; implementation stays paused. Frozen8e34ab32 build m7g6_build01 finished in9.788s before live cases. run.sh only sources installed environment and execs command; simulation.py validates/copies existing successful receipt. No per-box or execution rebuild in the inspected run/launch chain. Installed/source airport_loading.sdf bytes match: max_step_size .001s, target real_time_factor1.0. Actual C original3 host/sim clock ratios .99835-.99863 across its three cycles; no substantial simulation slow-motion observed. This is configured physics step, not clock-topic capture cadence or a new running-world physics query. Evidence: docs/status/evidence/joint_packing_search/20261128/build_and_physics_timing_question01.json. No new simulation or code change.

## Checkpoint -- 2026-11-29 09:05+0800 -- codex/gpt-6

User authorized5ms or10ms physics configurations. Prepared independent experiment world copies and matching legacy/joint profiles under docs/status/evidence/joint_packing_search/20261128/physics_step_variants01; preferred next rehearsal is joint5ms. Existing frozen1ms product/install and scored artifacts unchanged. Steps .005/.010s align with measured controller period .010s; real-time target remains1.0. Worlds differ only in physics name, max_step_size and existing plugin dt entry kept consistent; profile delta only world_sdf. Four installed-resolver checks PASS, full SDF CLI validation both PASS with installed model paths. First standalone validations lacked model URI search paths and failed; original logs and initial receipt preserved, no source change needed. Live step, contacts, attachment/release, tracking and sensor/capture acceptance not_evaluated. No simulation started; original implementation goal remains paused. Fortress reference: https://gazebosim.org/docs/fortress/sdf_worlds/ .
