# Evidence applicability and mechanically stopped qualification

Parent POST-REFACTOR-ACCEPTANCE-20261118; engineering subtask ACCEPTANCE-EVIDENCE-REPAIR generation1, owner eng/codex/gpt-6. Base7c7a08e9. Dependencies FINAL-QUALIFICATION-REPAIR and LONG-RUN-CAPTURE-REPAIR are pass. Claim only after GEN6 terminal Result, byte-drift audit and explicit StopAck/freeze release. User already authorized completion and necessary repairs; this plan adds no permission gate.

## Observations and scope

GEN6 CP0-6 pass, fresh3box3/3 and full reference audit pass. Seed0 stops after2 completions on standard-box SEARCH_INCOMPLETE with complete capture. Seed1 large first-box prepare stops at298.91s before execution: no execute goal, no execution directory,0 completed units,33 valid pose samples, owner-stopped reader/error empty,0 contact messages. The sensor producer explicitly publishes contact events only when contacts occur. The old recorder/audit treats nonempty contacts as unconditional completeness, yielding exit1 and four false capture-failure reasons. This is a stage-applicability/minimum-sample error; it is not proof of transport loss, contact freedom, physical full or unreachable large boxes.

GEN6 is terminal under its original rule, not retroactively passed. Its evaluator launched seed2 after the terminal STOP. Evaluator interrupted the runner after16.45s of first product preparation (no execute/motion); root sent a second SIGINT during cleanup, leaving metrics/pidfile. Root completed exact-owner cleanup. All originals remain preserved. Seed2 is engineering_preempted, not unstarted or uncharged. Any later seed2 case is a new prospective generation with an explicitly additional attempt.

No product, launch, controller, packing, observer, IDL, workload/profile, release/support/margin or speed change. Repair only offline verdict semantics, the already proven packing diagnostic and a narrow serial qualification owner. No added ROS participant. First fix ownership/applicability, then qualify controls, then dispatch.

## A. Reference minimum-sample applicability

Keep original recorder/source/schema and its exit/capture flags unchanged to avoid another collector version and unnecessary product reruns. At the official `reference_capture_audit.py` consumer, distinguish recorder error from its known v2 no-contact minimum-sample result. Independently prove pre-execution product stop from the complete driver record: declared refusal before first execution,0 completions, no execute-stage/goal and no runtime execution directory. Missing/contradictory driver evidence does not qualify.

Only for that proven pre-execution state may the exact empty v2 contact outcome (exit1, capture_complete=false, messages/received_bytes/pairs/tail all consistently empty, normal owner stop, no error) be classified as `contact_evidence=not_evaluated_stage_not_reached`, minimum sample1, actual0. Required pose/owner/cadence/storage/hash checks still all apply. Verify the original empty tail's hash/size explicitly; do not manufacture messages or suppress actual process/pose errors. Record why the raw v2 exit1 is expected; preserve it. If execution or a completion was reached, no-contact evidence keeps the existing refusal. Neither allowed nor refused silence proves collision freedom.

The new judgment is separately identified. Rejudge immutable GEN6 seed1 with its actual process exit1, new result path and input/judge hashes; never overwrite its old fail. Recheck GEN6 positive3box/seed0 against the new judge. No live seed1 retry.

## B. Actual runtime parameters in packing diagnosis

Implement `PACKING_DIAGNOSTIC_PARAMETER_REPAIR_20261119.md` as a scoped part of this subtask. Mandatory actual .02/0 policy from run receipt; finite/nonnegative types; no current fallback. Archived active scene and release constants remain authoritative. Machine outcome, prefix/cardinality/pose association and renderer epoch/clearance/unassigned-time metadata must be actual case values. Preserve original failed diagnostic and evidence-only copy. No product thresholds change.

## C. One serial owner for future qualification

Add a focused `scripts/production/qualification_campaign.py`, not a second planning framework. It reads one frozen JSON list of exact child argv/run paths plus a separate explicit caller-owned control file (`campaign_id`, state run/stop, reason). Validate matching identity, source/config hashes and fresh case/result paths before launch; stop/malformed/missing control refuses before creating a child. Root can atomically stop through that control. A single process owns one child at a time; poll control and forward at most one SIGINT on cancellation, allow owned cleanup to finish, retain original logs/exit/partial manifests. Repeated stop notifications must not interrupt cleanup a second time. No global process-pattern kill.

After each child, derive continuation from actual manifest+driver: complete capture plus success or the explicitly allowed bounded search/observation/no-admissible/cap stop may continue. Missing artifacts, capture/execution failure, administrator stop or unknown classification terminates the campaign automatically. Persist terminal result and consumed case identity; reinvocation cannot restart it. No read-and-ignore thread message, fuzzy pgrep, automatic retry, case-directory rename or partial sequence splicing. The evaluator runs the one frozen owner command, then records/analyzes results; it does not hand-launch simulation siblings.

## Decision-complete controls

All controls once each, AND over distinct behavior cases, no population reliability claim. New control verdict/exit must be computed from actual artifacts; missing samples are explicit not_evaluated. Use the unchanged Humble production/run.sh environment for custom CDR replay. No Gazebo is needed for these offline repairs.

- Reference official CLI: actual GEN6 seed1 exit1 → exit0/PASS for required pre-execution reference scope, contacts not_evaluated(actual0/min1); actual GEN63box and seed0 → exit0/PASS with observed contacts. Negative cases each nonzero/INCOMPLETE with exact violated reason: execution goal present, execution directory present, completed unit present, incomplete/missing driver evidence, missing/corrupt pose, cadence/interval gap, owner stop absent, capture error, nonempty stream with process exit1, inconsistent zero counters, missing/altered empty tail. Do not let applicability override any negative pose/owner test.
- Packing official CLI matrix and render checks exactly as the parameter-repair plan; immutable GEN6 healthy3prefixes and malformed/missing/invalid policy/source cases. Missing archive cannot invoke current kernel. Healthy annotations must vary with actual input rather than fixed2/.05/3.782.
- Campaign actual CLI with small synthetic child processes writing declared run manifests: healthy then healthy; bounded-search stop then next; capture failure prevents next; execution failure prevents next; unknown/missing manifest prevents next; initial stop/missing/malformed control creates no child; identity drift prevents child; stop during live child sends one signal and waits for cleanup even if control is rewritten; completed invocation refuses reuse; existing case output refuses overwrite. Expected concrete exit/verdict/reason and child-start/signal counters are recorded through gate_controls.py. Synthetic controls are not product evidence.
- Focused behavioral pytest collection/execution identities; existing source tests once for affected closure, no source-text assertions. Installed product/source/profile/native hashes must stay exact; no product rebuild for offline script changes.
- Nearest SIMULATION/production docs and existing regression-closure skill get the case→cause→prevention ledger. Include event-driven data applicability and actual control-file ownership; no generic parallel rule tree. Skill quick_validate, role format and syntax checks.

## Requalification scope after repair

Freeze a new GEN7 plan/owner contract. Bind the unchanged2275 product-source files, installed modules/native libraries, build/profile/workloads and live-path producer scripts against GEN6. Reuse actual GEN6 three-box3/3 and seed0 complete results with explicit identity proof; seed1 gets a separate scoped offline rejudgment of its existing pre-execution evidence and retains its original verdict. No replay of their product workload. GEN4/5/6 historical campaign statuses remain unchanged; global frame27 still pending.

GEN7 may spend exactly one newly declared additional fresh-world seed2 case (30 cap, unchanged workload2/profile/domain7/observerRGB-D), explicitly linked to the interrupted GEN6 seed2 preparation attempt. No sequence splicing. Use the qualified single owner/control file, full existing capture and timing. Existing unchanged startup rehearsal evidence can be reused only with exact native/launch/readiness dependency proof; no startup behavior changed here. Product failure/capture failure stops; qualified search/observation/no-admissible/cap stops finish its finite sequence. Preserve remaining missing physical-capacity or optimizer facts. Do not infer success rate or density gain from this finite set.

## Evidence and closure

`docs/status/evidence/final_qualification/20261119/evidence_repair/`: report, machine summary, original controls including failures, new reference rejudgments, packing statistics/figures, command/exit ledgers and SHA inventory. Preserve product/raw identities. Eng role note, commit and authoritative Result. Then actual read-only Claude GEN7 dispatch through the single owner, final integration report and case/limit ledger. No final-only promise substitutes for the remaining case.
